//! The app's USB device (r353): console and PC link at the same time.
//!
//! One composite device, 2E3C:5558 (the stock FNB58 id, the one OpenFNB58
//! looks for):
//!   interface 0+1  CDC ACM console, the vendor cdc_class.c, EP1 and EP2
//!   interface 2    the FNB58 HID measurement interface, fnb58_hid.c, EP3
//!
//! r357: SETTINGS > PC PROTOCOL = K2 makes it 0716:5060, a WITRN K2 to the PC
//! programs, with the same interfaces.
//!
//! This file owns the descriptors and hands every request and endpoint
//! event to the class it belongs to. The bootloader keeps its own plain
//! CDC device, 2E3C:5740.

#include "at32f403a_407_conf.h"
#include "usb_conf.h"
#include "usbd_core.h"
#include "usbd_int.h"
#include "usbd_sdr.h"
#include "cdc_class.h"
#include "fnb58_hid.h"

#define IF_CDC_CTRL  0
#define IF_CDC_DATA  1
#define IF_HID       2
#define IF_COUNT     3
#define IF_NONE      0xFF

#define STRING_CONSOLE 6 /* the vendor core serves strings 0..5 itself */

#define MCU_ID1 (0x1FFFF7E8)
#define MCU_ID2 (0x1FFFF7EC)
#define MCU_ID3 (0x1FFFF7F0)

extern cdc_struct_type cdc_struct;

/* The interface whose control OUT data stage is running. */
static uint8_t g_ctrl_out_if = IF_NONE;

/* ------------------------------------------------------------------ */
/* descriptors                                                         */
/* ------------------------------------------------------------------ */

static uint8_t g_device_desc[18] =
{
  0x12,                   /* bLength */
  0x01,                   /* bDescriptorType (DEVICE) */
  0x00, 0x02,             /* bcdUSB 2.00 */
  0xEF, 0x02, 0x01,       /* class: interface associations are used */
  0x40,                   /* bMaxPacketSize0 */
  0x3C, 0x2E,             /* idVendor  0x2E3C (FNIRSI) */
  0x58, 0x55,             /* idProduct 0x5558 (FNB58) */
  0x00, 0x02,             /* bcdDevice 2.00 (1.00 was the HID-only device) */
  0x01,                   /* iManufacturer */
  0x02,                   /* iProduct */
  0x03,                   /* iSerialNumber */
  0x01                    /* bNumConfigurations */
};

#define CONFIG_DESC_SIZE 107
/* The HID class descriptor: before it the configuration, the console (43) and
   the HID interface descriptor. */
#define HID_CLASS_DESC_AT (9 + 8 + 35 + 23 + 9)

static uint8_t g_config_desc[CONFIG_DESC_SIZE] =
{
  /* configuration */
  0x09, 0x02,
  CONFIG_DESC_SIZE, 0x00, /* wTotalLength */
  IF_COUNT,               /* bNumInterfaces */
  0x01,                   /* bConfigurationValue */
  0x04,                   /* iConfiguration */
  0xC0,                   /* bmAttributes: self powered */
  0x32,                   /* MaxPower 100 mA */

  /* interface association: the console is interfaces 0 and 1 */
  0x08, 0x0B,
  IF_CDC_CTRL, 0x02,      /* bFirstInterface, bInterfaceCount */
  0x02, 0x02, 0x01,       /* CDC, ACM, AT commands */
  STRING_CONSOLE,         /* iFunction */

  /* interface 0: CDC control */
  0x09, 0x04,
  IF_CDC_CTRL, 0x00,
  0x01,                   /* bNumEndpoints */
  0x02, 0x02, 0x01,       /* CDC, ACM, AT commands */
  STRING_CONSOLE,         /* iInterface */
  0x05, 0x24, 0x00, 0x10, 0x01,               /* header, CDC 1.10 */
  0x05, 0x24, 0x01, 0x00, IF_CDC_DATA,        /* call management */
  0x04, 0x24, 0x02, 0x02,                     /* ACM: line coding */
  0x05, 0x24, 0x06, IF_CDC_CTRL, IF_CDC_DATA, /* union */
  0x07, 0x05, USBD_CDC_INT_EPT, 0x03, USBD_CDC_CMD_MAXPACKET_SIZE, 0x00, 0xFF,

  /* interface 1: CDC data */
  0x09, 0x04,
  IF_CDC_DATA, 0x00,
  0x02,                   /* bNumEndpoints */
  0x0A, 0x00, 0x00,       /* CDC data */
  0x00,                   /* iInterface */
  0x07, 0x05, USBD_CDC_BULK_IN_EPT, 0x02, USBD_CDC_IN_MAXPACKET_SIZE, 0x00, 0x00,
  0x07, 0x05, USBD_CDC_BULK_OUT_EPT, 0x02, USBD_CDC_OUT_MAXPACKET_SIZE, 0x00, 0x00,

  /* interface 2: HID */
  0x09, 0x04,
  IF_HID, 0x00,
  0x02,                   /* bNumEndpoints */
  0x03, 0x00, 0x00,       /* HID, no boot protocol */
  0x05,                   /* iInterface */
  FNB58_HID_CLASS_DESC,
  0x07, 0x05, FNB58_HID_IN_EPT, 0x03, FNB58_HID_PS, 0x00, 0x01,
  0x07, 0x05, FNB58_HID_OUT_EPT, 0x03, FNB58_HID_PS, 0x00, 0x01
};

static uint8_t g_langid[4] = { 0x04, 0x03, 0x09, 0x04 };

static uint8_t g_string[64];

static usbd_desc_t device_descriptor = { sizeof(g_device_desc), g_device_desc };
static usbd_desc_t config_descriptor = { CONFIG_DESC_SIZE, g_config_desc };
static usbd_desc_t langid_descriptor = { sizeof(g_langid), g_langid };
static usbd_desc_t string_descriptor;

static usbd_desc_t *string_desc(const char *s)
{
  uint16_t n = 2;
  while(*s != '\0' && n + 2 <= sizeof(g_string))
  {
    g_string[n++] = (uint8_t)*s++;
    g_string[n++] = 0x00;
  }
  g_string[0] = (uint8_t)n;
  g_string[1] = 0x03;
  string_descriptor.length = n;
  string_descriptor.descriptor = g_string;
  return &string_descriptor;
}

static char *hex(char *out, uint32_t value, uint8_t digits)
{
  while(digits--)
  {
    uint8_t nib = value >> 28;
    *out++ = nib < 10 ? '0' + nib : 'A' + nib - 10;
    value <<= 4;
  }
  return out;
}

static usbd_desc_t *get_device(void)       { return &device_descriptor; }
static usbd_desc_t *get_config(void)       { return &config_descriptor; }
static usbd_desc_t *get_none(void)         { return NULL; }
static usbd_desc_t *get_langid(void)       { return &langid_descriptor; }
static usbd_desc_t *get_manufacturer(void) { return string_desc(fnb58_hid_k2 ? "WITRN" : "FNIRSI"); }
static usbd_desc_t *get_product(void)      { return string_desc(fnb58_hid_k2 ? "WITRN.K2" : "FNB58"); }
/* Windows gives a program the interface's name as the product name of a
   composite device, and WITRN's PC program looks for "WITRN.K2" there. */
static usbd_desc_t *get_interface(void)    { return string_desc(fnb58_hid_k2 ? "WITRN.K2" : "FNB58 PC Link"); }
static usbd_desc_t *get_config_name(void)  { return string_desc("Console + PC Link"); }

/* r357: which device to be, FNB58 or (nonzero) WITRN K2. Off the bus only. */
void fnb58_composite_identity(uint8_t k2)
{
  uint16_t vid = k2 ? 0x0716 : 0x2E3C;
  uint16_t pid = k2 ? 0x5060 : 0x5558;
  fnb58_hid_k2 = k2;
  g_device_desc[8] = (uint8_t)vid;
  g_device_desc[9] = vid >> 8;
  g_device_desc[10] = (uint8_t)pid;
  g_device_desc[11] = pid >> 8;
  g_config_desc[HID_CLASS_DESC_AT + FNB58_HID_CLASS_DESC_SIZE_AT] =
    k2 ? FNB58_HID_K2_REPORT_DESC_SIZE : FNB58_HID_REPORT_DESC_SIZE;
}

/* The vendor CDC serial scheme (MCU unique id) plus a 'C'. Windows keeps
   the driver it chose for an id + serial it has seen before; the HID-only
   device of r134..r352 had this id and the serial without the 'C'. */
static usbd_desc_t *get_serial(void)
{
  char serial[14];
  char *p = hex(serial, *(uint32_t *)MCU_ID1 + *(uint32_t *)MCU_ID3, 8);
  p = hex(p, *(uint32_t *)MCU_ID2, 4);
  *p++ = 'C';
  *p = '\0';
  return string_desc(serial);
}

usbd_desc_handler fnb58_composite_desc_handler =
{
  get_device,
  get_none,         /* device qualifier: full speed only */
  get_config,
  get_none,         /* other speed */
  get_langid,
  get_manufacturer,
  get_product,
  get_serial,
  get_interface,
  get_config_name
};

/* ------------------------------------------------------------------ */
/* class handlers                                                      */
/* ------------------------------------------------------------------ */

static usb_sts_type composite_init(void *udev)
{
  g_ctrl_out_if = IF_NONE;
  ((usbd_core_type *)udev)->old_conn_state = USB_CONN_STATE_CONFIGURED;
  cdc_class_handler.init_handler(udev);
  return fnb58_hid_init(udev);
}

static usb_sts_type composite_clear(void *udev)
{
  cdc_class_handler.clear_handler(udev);
  return fnb58_hid_clear(udev);
}

static usb_sts_type composite_setup(void *udev, usb_setup_type *setup)
{
  usbd_core_type *pudev = (usbd_core_type *)udev;
  uint8_t type = setup->bmRequestType & USB_REQ_TYPE_RESERVED;

  switch(setup->bmRequestType & USB_REQ_RECIPIENT_MASK)
  {
    case USB_REQ_RECIPIENT_INTERFACE:
    {
      uint8_t interface = (uint8_t)setup->wIndex;
      if(interface >= IF_COUNT)
      {
        usbd_ctrl_unsupport(pudev);
        return USB_FAIL; /* no status stage after the stall */
      }
      if(type != USB_REQ_TYPE_STANDARD && setup->wLength != 0 &&
         (setup->bmRequestType & USB_REQ_DIR_DTH) == 0)
      {
        g_ctrl_out_if = interface;
      }
      return (interface == IF_HID) ? fnb58_hid_setup(udev, setup)
                                   : cdc_class_handler.setup_handler(udev, setup);
    }

    case USB_REQ_RECIPIENT_ENDPOINT:
      /* Halt set/clear: the core has done it and sends the status. */
      if(type != USB_REQ_TYPE_STANDARD)
      {
        usbd_ctrl_unsupport(pudev);
      }
      return USB_OK;

    default:
      if(type != USB_REQ_TYPE_STANDARD)
      {
        usbd_ctrl_unsupport(pudev);
      }
      else if(setup->bRequest == USB_STD_REQ_GET_DESCRIPTOR)
      {
        /* A string index the core does not know. */
        if((uint8_t)setup->wValue == STRING_CONSOLE)
        {
          usbd_desc_t *desc = string_desc("FNB58 Console");
          usbd_ctrl_send(pudev, desc->descriptor, MIN(desc->length, setup->wLength));
        }
        else
        {
          usbd_ctrl_unsupport(pudev);
        }
      }
      /* Else the remote wakeup feature: the core sends the status. */
      return USB_OK;
  }
}

static usb_sts_type composite_ept0_tx(void *udev)
{
  (void)udev;
  return USB_OK;
}

static usb_sts_type composite_ept0_rx(void *udev)
{
  uint8_t interface = g_ctrl_out_if;
  g_ctrl_out_if = IF_NONE;
  if(interface == IF_HID)
  {
    return fnb58_hid_ept0_rx(udev);
  }
  if(interface != IF_NONE)
  {
    return cdc_class_handler.ept0_rx_handler(udev);
  }
  return USB_OK;
}

/* The core passes endpoint numbers, without the direction bit. The CDC
   handlers take any endpoint as theirs, so only their own reach them. */
static usb_sts_type composite_in(void *udev, uint8_t ept_num)
{
  switch(ept_num & 0x7F)
  {
    case USBD_CDC_BULK_IN_EPT & 0x7F:
      return cdc_class_handler.in_handler(udev, ept_num);
    case FNB58_HID_IN_EPT & 0x7F:
      return fnb58_hid_in(udev);
    default:
      return USB_OK;
  }
}

static usb_sts_type composite_out(void *udev, uint8_t ept_num)
{
  switch(ept_num & 0x7F)
  {
    case USBD_CDC_BULK_OUT_EPT:
      return cdc_class_handler.out_handler(udev, ept_num);
    case FNB58_HID_OUT_EPT:
      return fnb58_hid_out(udev);
    default:
      return USB_OK;
  }
}

static usb_sts_type composite_sof(void *udev)
{
  (void)udev;
  return USB_OK;
}

/* The vendor core puts old_conn_state back at every wakeup. That is wrong in
   two cases, corrected here. A reset ends a suspend: when both interrupts are
   pending the core handles the reset first, and the wakeup then restored
   CONFIGURED, so the host's SET_ADDRESS was refused. And a second suspend
   interrupt saved SUSPENDED itself as the state to go back to. */
static usb_sts_type composite_event(void *udev, usbd_event_type event)
{
  static usbd_conn_state awake = USB_CONN_STATE_DEFAULT;
  usbd_core_type *pudev = (usbd_core_type *)udev;
  switch(event)
  {
    case USBD_RESET_EVENT:
      pudev->old_conn_state = USB_CONN_STATE_DEFAULT;
      g_ctrl_out_if = IF_NONE;
      fnb58_hid_reset();
      break;
    case USBD_SUSPEND_EVENT:
      if(pudev->old_conn_state == USB_CONN_STATE_SUSPENDED)
      {
        pudev->old_conn_state = awake;
      }
      awake = pudev->old_conn_state;
      break;
    default:
      break;
  }
  return USB_OK;
}

/* The vendor CDC code finds its state through pdata. */
usbd_class_handler fnb58_composite_class_handler =
{
  composite_init,
  composite_clear,
  composite_setup,
  composite_ept0_tx,
  composite_ept0_rx,
  composite_in,
  composite_out,
  composite_sof,
  composite_event,
  &cdc_struct
};

_Static_assert(sizeof(g_config_desc) == 9 + 8 + 35 + 23 + 32, "configuration length");
