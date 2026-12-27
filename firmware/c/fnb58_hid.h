//! The FNB58 HID measurement interface, as fnb58_composite.c uses it.
#ifndef FNB58_HID_H
#define FNB58_HID_H

#include "usbd_core.h"

/* The stock device's endpoints (OpenFNB58 notes). */
#define FNB58_HID_IN_EPT   0x83
#define FNB58_HID_OUT_EPT  0x03
#define FNB58_HID_PS       64

#define FNB58_HID_REPORT_DESC_SIZE 34
#define FNB58_HID_K2_REPORT_DESC_SIZE 27

/* The HID class descriptor: HID 1.11, one report descriptor. It is part of
   the configuration and is also requested on its own. As a K2 the size byte
   (FNB58_HID_CLASS_DESC_SIZE_AT) is the other one. */
#define FNB58_HID_CLASS_DESC \
  0x09, 0x21, 0x11, 0x01, 0x00, 0x01, 0x22, FNB58_HID_REPORT_DESC_SIZE, 0x00

#define FNB58_HID_CLASS_DESC_SIZE_AT 7

/* r357: nonzero while the device presents itself as a WITRN K2. Changed only
   while it is off the bus (fnb58_usb_identity). */
extern uint8_t fnb58_hid_k2;

usb_sts_type fnb58_hid_init(void *udev);
usb_sts_type fnb58_hid_clear(void *udev);
usb_sts_type fnb58_hid_setup(void *udev, usb_setup_type *setup);
usb_sts_type fnb58_hid_ept0_rx(void *udev);
usb_sts_type fnb58_hid_in(void *udev);
usb_sts_type fnb58_hid_out(void *udev);
void fnb58_hid_reset(void);

#endif
