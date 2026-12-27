//! Vendor USB stack glue for the FNB58 bring-up.
//!
//! Mirrors the vendor `virtual_comport` example: CDC class on the USBFS
//! cell, HICK-48 MHz USB clock with ACC auto-calibration (crystalless,
//! the vendor's own recipe), interrupt-driven (USBFS lines L/H both
//! wired to the same handler). The Rust side calls `fnb58_usb_init`
//! once and `fnb58_usb_poll` from its main loop; echo is done via the
//! vendor `usb_vcp_get_rxdata`/`usb_vcp_send_data` API.

#include "at32f403a_407_conf.h"
#include "usb_conf.h"
#include "usbd_core.h"
#include "usbd_int.h"
#include "cdc_class.h"

usbd_core_type usb_core_dev;

extern void fnb58_usbd_event_hook(void);
extern usbd_class_handler fnb58_composite_class_handler;
extern usbd_desc_handler fnb58_composite_desc_handler;
extern void fnb58_composite_identity(uint8_t k2);

/* r357: change to the other identity, in two steps with time between them for
   the host to see the device gone. */
void fnb58_usb_leave(void)
{
  usbd_disconnect(&usb_core_dev);
}

void fnb58_usb_return(uint32_t k2)
{
  fnb58_composite_identity(k2 != 0);
  usbd_connect(&usb_core_dev);
}

/* Enumerate as the composite device: console + PC link (fnb58_composite.c),
   an FNB58 or (k2 nonzero) a WITRN K2. */
void fnb58_usb_init(uint32_t k2)
{
  fnb58_composite_identity(k2 != 0);
  /* The 48 MHz USB clock is already programmed by the Rust clock setup:
     192 MHz PLL from the 8 MHz crystal (vendor-proven on this board) with
     CRM_USB_DIV_4. The example does not reset the cell here - neither do
     we. Init order matches the vendor virtual_comport example exactly:
     clock enable, usbd_core_init, connect (NVIC is unmasked by main). */
  crm_periph_clock_enable(CRM_USB_PERIPH_CLOCK, TRUE);

  usbd_core_init(&usb_core_dev, USB, &fnb58_composite_class_handler,
                 &fnb58_composite_desc_handler, 0);

  usbd_connect(&usb_core_dev);
}

/* The endpoints may only be armed while the host has the device configured:
   between a bus reset and the configuration their registers are cleared, and
   arming one makes it answer as endpoint 0. The USB interrupt changes that
   state, so it is held off from the check to the end of the transfer setup.
   Returns 1 when configured; fnb58_usb_unlock follows in either case. */
uint32_t fnb58_usb_lock(uint32_t *primask)
{
  *primask = __get_PRIMASK();
  __disable_irq();
  return (usb_core_dev.conn_state == USB_CONN_STATE_CONFIGURED) ? 1 : 0;
}

void fnb58_usb_unlock(uint32_t primask)
{
  __set_PRIMASK(primask);
}

uint16_t fnb58_usb_recv(uint8_t *buffer)
{
  uint32_t primask;
  uint16_t len = 0;
  if(fnb58_usb_lock(&primask))
  {
    len = usb_vcp_get_rxdata(&usb_core_dev, buffer);
  }
  fnb58_usb_unlock(primask);
  return len;
}

/* Rust contract: 0 = packet accepted, nonzero = endpoint busy or no host.
 * usb_vcp_send_data returns error_status, where (at32f403a_407.h)
 * ERROR = 0 and SUCCESS = 1 - the opposite ordering. Translate here so
 * the Rust side can never mix them up again. */
int32_t fnb58_usb_send(const uint8_t *data, uint16_t len)
{
  uint32_t primask;
  int32_t busy = 1;
  if(fnb58_usb_lock(&primask))
  {
    busy = (usb_vcp_send_data(&usb_core_dev, (uint8_t *)data, len) == SUCCESS) ? 0 : 1;
  }
  fnb58_usb_unlock(primask);
  return busy;
}

/* USB interrupt lines: the vendor example uses the L line; H is wired to
   the same handler so either remap state works. */
void USBFS_L_CAN1_RX0(void)
{
  usbd_irq_handler(&usb_core_dev);
  fnb58_usbd_event_hook();
}

void USBFS_H_CAN1_TX(void)
{
  usbd_irq_handler(&usb_core_dev);
  fnb58_usbd_event_hook();
}

/* ACC calibration-ready / reference-lost service (vendor acc example).
   The vector symbol must be named ACC, which collides with the vendor's
   peripheral-pointer macro - drop the macro for this translation unit. */
#undef ACC
void ACC(void)
{
  if(acc_interrupt_flag_get(ACC_CALRDY_FLAG) != RESET)
  {
    acc_flag_clear(ACC_CALRDY_FLAG);
  }
  if(acc_interrupt_flag_get(ACC_RSLOST_FLAG) != RESET)
  {
    acc_flag_clear(ACC_RSLOST_FLAG);
  }
}

/* The vendor CDC class applies new line coding through this example-side
   hook; the FNB58 bridge has no USART behind the CDC, so it is a no-op. */
void usb_usart_config(linecoding_type linecoding)
{
  (void)linecoding;
}

/* Returns 1 when the USB host has configured the device (CDC ready). */
uint32_t fnb58_usb_configured(void)
{
  return (usb_core_dev.conn_state == USB_CONN_STATE_CONFIGURED) ? 1 : 0;
}

/* Vendor usbd_core.c calls usb_delay_ms between init steps. */
volatile uint32_t fnb58_delay_ticks = 0;

void usb_delay_ms(uint32_t ms)
{
  /* ~ms at 48-192 MHz; the vendor uses this for a 10 ms settle wait. */
  while(ms--)
  {
    for(volatile uint32_t i = 0; i < 48000; i++)
    {
      __asm volatile ("nop");
    }
  }
}
