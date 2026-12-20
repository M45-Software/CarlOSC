// SPDX-License-Identifier: MPL-2.0
#pragma once
#if defined(CARLOSC_USB_CDC)
#include "usb_cdc.hpp"
#else
#include "usb_tmc.hpp"
#endif

namespace carl::usb {
#if defined(CARLOSC_USB_CDC)
using Transport = UsbCdc;
#else
using Transport = UsbTmc;
#endif
enum class Prepare : uint8_t { Pending, Ready, Failed };
void beginPrepare();
Prepare pollPrepare();
bool attach();
void disconnect();
void powerDown();
unsigned frameNumber();
bool connected();
bool faulted();
void service(Transport &transport);
bool pending(const Transport &transport);
}
