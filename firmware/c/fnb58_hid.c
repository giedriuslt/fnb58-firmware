//! The FNB58 HID measurement interface (r134) - the PC link.
//!
//! The stock FNB58's measurement interface, so the OpenFNB58 tools
//! (github.com/yeckel/OpenFNB58) work unmodified: interrupt endpoints 0x83
//! (IN) and 0x03 (OUT), 64-byte un-numbered input/output reports. Since
//! r353 it is one interface of the composite device in fnb58_composite.c,
//! next to the console.
//!
//! Protocol (64-byte reports, CRC-8 poly 0x39 init 0x42 over bytes
//! 1..62 in byte 63): host commands AA 81 (INIT1) / AA 82 (INIT2) /
//! AA 83 (POLL); device streams AA 04 + 4 x 15-byte samples per report
//! (voltage u32/100000 V, current u32/100000 A, D+ u16/1000 V,
//! D- u16/1000 V, unknown u8, temp u16/10 C).
//!
//! This file is USB mechanics only: the endpoints and a command mailbox.
//! The Rust side samples the meter, builds the AA 04 reports and calls
//! fnb58_hid_tx / fnb58_hid_rx.

#include "at32f403a_407_conf.h"
#include "usb_conf.h"
#include "usbd_core.h"
#include "usbd_int.h"
#include "usbd_sdr.h"
#include "fnb58_hid.h"

/* Defined in fnb58_usb.c — one USB core, shared with the CDC class. */
extern usbd_core_type usb_core_dev;

/* fnb58_usb.c: interrupts off; true while the host has the device configured. */
extern uint32_t fnb58_usb_lock(uint32_t *primask);
extern void fnb58_usb_unlock(uint32_t primask);

/* A 64-byte host command waits in the mailbox (Rust, from the USB
   interrupt). */
extern void fnb58_hid_command_hook(void);

/* ------------------------------------------------------------------ */
/* class state                                                         */
/* ------------------------------------------------------------------ */

typedef struct
{
  volatile uint8_t tx_completed; /* IN report handed to the engine      */
  volatile uint8_t rx_ready;     /* OUT report waiting in cmd_mailbox   */
  uint8_t cmd_mailbox[FNB58_HID_PS]; /* latest host command (OUT EP)    */
  uint8_t ctrl_rx[FNB58_HID_PS];    /* SET_REPORT data stage buffer     */
  volatile uint16_t ctrl_rx_len;    /* pending SET_REPORT length        */
  uint8_t alt_setting;
} fnb58_hid_state_type;

static fnb58_hid_state_type g_hid;

/* ------------------------------------------------------------------ */
/* descriptors                                                         */
/* ------------------------------------------------------------------ */

/* Generic 64-byte in/out reports, vendor usage page, no report IDs
   (matches what both OpenFNB58 tools expect to read and write). */
static const uint8_t g_hid_report_desc[FNB58_HID_REPORT_DESC_SIZE] =
{
  0x06, 0x00, 0xFF,       /* Usage Page (Vendor Defined 0xFF00)   */
  0x09, 0x01,             /* Usage (0x01)                          */
  0xA1, 0x01,             /* Collection (Application)              */
  0x09, 0x02,             /*   Usage (0x02) - input report         */
  0x15, 0x00,             /*   Logical Minimum (0)                 */
  0x26, 0xFF, 0x00,       /*   Logical Maximum (255)               */
  0x75, 0x08,             /*   Report Size (8)                     */
  0x95, 0x40,             /*   Report Count (64)                   */
  0x81, 0x00,             /*   Input (Data,Var,Abs)                */
  0x09, 0x03,             /*   Usage (0x03) - output report        */
  0x15, 0x00,             /*   Logical Minimum (0)                 */
  0x26, 0xFF, 0x00,       /*   Logical Maximum (255)               */
  0x75, 0x08,             /*   Report Size (8)                     */
  0x95, 0x40,             /*   Report Count (64)                   */
  0x91, 0x00,             /*   Output (Data,Var,Abs)               */
  0xC0                    /* End Collection                        */
};

/* The K2's: the same 64 bytes each way, on the generic desktop page. */
static const uint8_t g_hid_k2_report_desc[FNB58_HID_K2_REPORT_DESC_SIZE] =
{
  0x05, 0x01,             /* Usage Page (Generic Desktop)          */
  0x09, 0x00,             /* Usage (Undefined)                     */
  0xA1, 0x01,             /* Collection (Application)              */
  0x15, 0x00,             /*   Logical Minimum (0)                 */
  0x25, 0xFF,             /*   Logical Maximum (-1, as the K2 has) */
  0x75, 0x08,             /*   Report Size (8)                     */
  0x95, 0x40,             /*   Report Count (64)                   */
  0x19, 0x01,             /*   Usage Minimum (1)                   */
  0x29, 0x08,             /*   Usage Maximum (8)                   */
  0x81, 0x06,             /*   Input (Data,Var,Rel)                */
  0x19, 0x01,             /*   Usage Minimum (1)                   */
  0x29, 0x08,             /*   Usage Maximum (8)                   */
  0x91, 0x02,             /*   Output (Data,Var,Abs)               */
  0xC0                    /* End Collection                        */
};

uint8_t fnb58_hid_k2;

static uint8_t g_hid_class_desc[9] = { FNB58_HID_CLASS_DESC };

/* ------------------------------------------------------------------ */
/* class handlers                                                      */
/* ------------------------------------------------------------------ */

usb_sts_type fnb58_hid_init(void *udev)
{
  usbd_core_type *pudev = (usbd_core_type *)udev;

  usbd_ept_buf_custom_define(pudev, FNB58_HID_IN_EPT, EPT3_TX_ADDR);
  usbd_ept_buf_custom_define(pudev, FNB58_HID_OUT_EPT, EPT3_RX_ADDR);
  usbd_ept_open(pudev, FNB58_HID_IN_EPT, EPT_INT_TYPE, FNB58_HID_PS);
  usbd_ept_open(pudev, FNB58_HID_OUT_EPT, EPT_INT_TYPE, FNB58_HID_PS);

  g_hid.tx_completed = 1;
  g_hid.rx_ready = 0;
  g_hid.alt_setting = 0;
  usbd_ept_recv(pudev, FNB58_HID_OUT_EPT, g_hid.cmd_mailbox, FNB58_HID_PS);

  return USB_OK;
}

usb_sts_type fnb58_hid_clear(void *udev)
{
  usbd_core_type *pudev = (usbd_core_type *)udev;
  usbd_ept_close(pudev, FNB58_HID_IN_EPT);
  usbd_ept_close(pudev, FNB58_HID_OUT_EPT);
  return USB_OK;
}

usb_sts_type fnb58_hid_setup(void *udev, usb_setup_type *setup)
{
  usbd_core_type *pudev = (usbd_core_type *)udev;

  switch(setup->bmRequestType & USB_REQ_TYPE_RESERVED)
  {
    case USB_REQ_TYPE_STANDARD:
      switch(setup->bRequest)
      {
        case USB_STD_REQ_GET_DESCRIPTOR:
          /* wValue high byte selects the HID descriptor type. These
             arrive as interface-recipient requests and land here via
             usbd_interface_request; the device-recipient descriptor
             path in usbd_sdr.c never sees them. */
          if((setup->bmRequestType & 0x1F) == 0x01)
          {
            switch(setup->wValue >> 8)
            {
              case 0x21: /* HID class descriptor */
                g_hid_class_desc[FNB58_HID_CLASS_DESC_SIZE_AT] =
                  fnb58_hid_k2 ? FNB58_HID_K2_REPORT_DESC_SIZE
                               : FNB58_HID_REPORT_DESC_SIZE;
                usbd_ctrl_send(pudev, g_hid_class_desc,
                               MIN(sizeof(g_hid_class_desc), setup->wLength));
                break;
              case 0x22: /* HID report descriptor */
                if(fnb58_hid_k2)
                {
                  usbd_ctrl_send(pudev, (uint8_t *)g_hid_k2_report_desc,
                                 MIN(sizeof(g_hid_k2_report_desc), setup->wLength));
                }
                else
                {
                  usbd_ctrl_send(pudev, (uint8_t *)g_hid_report_desc,
                                 MIN(sizeof(g_hid_report_desc), setup->wLength));
                }
                break;
              default:
                usbd_ctrl_unsupport(pudev);
                break;
            }
          }
          else
          {
            usbd_ctrl_unsupport(pudev);
          }
          break;
        case USB_STD_REQ_GET_INTERFACE:
        {
          static uint8_t if_alt = 0;
          if_alt = g_hid.alt_setting;
          usbd_ctrl_send(pudev, &if_alt, 1);
          break;
        }
        case USB_STD_REQ_SET_INTERFACE:
          g_hid.alt_setting = (uint8_t)setup->wValue;
          break;
        default:
          usbd_ctrl_unsupport(pudev);
          break;
      }
      break;

    case USB_REQ_TYPE_CLASS:
      switch(setup->bRequest)
      {
        case 0x01: /* GET_REPORT: hand back the last stream report slot */
          if(setup->bmRequestType & USB_REQ_DIR_DTH)
          {
            static uint8_t report[FNB58_HID_PS];
            usbd_ctrl_send(pudev, report, MIN(FNB58_HID_PS, setup->wLength));
          }
          else
          {
            usbd_ctrl_unsupport(pudev);
          }
          break;
        case 0x02: /* GET_IDLE */
        {
          static uint8_t idle = 0;
          if(setup->bmRequestType & USB_REQ_DIR_DTH)
          {
            usbd_ctrl_send(pudev, &idle, 1);
          }
          else
          {
            usbd_ctrl_unsupport(pudev);
          }
          break;
        }
        case 0x0A: /* SET_IDLE: accept, no data stage */
          break;
        case 0x09: /* SET_REPORT: hosts without an OUT endpoint write
                      commands here; feed them to the same mailbox */
          if(setup->wLength)
          {
            uint16_t len = setup->wLength;
            if(len > FNB58_HID_PS)
            {
              len = FNB58_HID_PS;
            }
            g_hid.ctrl_rx_len = len;
            usbd_ctrl_recv(pudev, g_hid.ctrl_rx, len);
          }
          break;
        default:
          usbd_ctrl_unsupport(pudev);
          break;
      }
      break;

    default:
      usbd_ctrl_unsupport(pudev);
      break;
  }
  return USB_OK;
}

usb_sts_type fnb58_hid_ept0_rx(void *udev)
{
  usbd_core_type *pudev = (usbd_core_type *)udev;
  if(g_hid.ctrl_rx_len)
  {
    /* SET_REPORT data stage completed: deliver it like an OUT report. */
    uint16_t len = usbd_get_recv_len(pudev, 0);
    if(len > g_hid.ctrl_rx_len)
    {
      len = g_hid.ctrl_rx_len;
    }
    if(len == FNB58_HID_PS)
    {
      for(uint16_t i = 0; i < FNB58_HID_PS; i++)
      {
        g_hid.cmd_mailbox[i] = g_hid.ctrl_rx[i];
      }
      g_hid.rx_ready = 1;
      fnb58_hid_command_hook();
    }
    g_hid.ctrl_rx_len = 0;
  }
  return USB_OK;
}

usb_sts_type fnb58_hid_in(void *udev)
{
  (void)udev;
  g_hid.tx_completed = 1;
  return USB_OK;
}

usb_sts_type fnb58_hid_out(void *udev)
{
  usbd_core_type *pudev = (usbd_core_type *)udev;
  /* A short packet cannot be a command; re-arm and drop it. */
  if(usbd_get_recv_len(pudev, FNB58_HID_OUT_EPT) == FNB58_HID_PS)
  {
    g_hid.rx_ready = 1; /* mailbox holds the full 64-byte report */
    fnb58_hid_command_hook();
  }
  usbd_ept_recv(pudev, FNB58_HID_OUT_EPT, g_hid.cmd_mailbox, FNB58_HID_PS);
  return USB_OK;
}

void fnb58_hid_reset(void)
{
  g_hid.tx_completed = 1;
  g_hid.rx_ready = 0;
}

/* ------------------------------------------------------------------ */
/* Rust-facing API                                                     */
/* ------------------------------------------------------------------ */

/* Send one 64-byte report on the IN endpoint. Returns 0 when accepted,
   1 while the previous report is still in flight or no host has
   configured the device (the caller drops it). Same return contract as
   fnb58_usb_send. */
int32_t fnb58_hid_tx(const uint8_t *report)
{
  uint32_t primask;
  int32_t busy = 1;
  if(fnb58_usb_lock(&primask) && g_hid.tx_completed)
  {
    g_hid.tx_completed = 0;
    usbd_ept_send(&usb_core_dev, FNB58_HID_IN_EPT, (uint8_t *)report, FNB58_HID_PS);
    busy = 0;
  }
  fnb58_usb_unlock(primask);
  return busy;
}

/* Copy out the pending host command (a full 64-byte OUT report).
   Returns 64 when one was waiting, 0 otherwise. */
uint16_t fnb58_hid_rx(uint8_t *buffer)
{
  if(!g_hid.rx_ready)
  {
    return 0;
  }
  g_hid.rx_ready = 0;
  for(uint16_t i = 0; i < FNB58_HID_PS; i++)
  {
    buffer[i] = g_hid.cmd_mailbox[i];
  }
  return FNB58_HID_PS;
}
