// SPDX-License-Identifier: MPL-2.0
#include "usb_transport.hpp"
#include "usbd_ctlreq.h"
#include "usbd_core.h"
#include <algorithm>
#include <cstring>

namespace {
constexpr uint8_t BulkOut = 0x01, BulkIn = 0x81;
constexpr uint8_t ControlOut = 0x00, ControlIn = 0x80;
constexpr uint8_t RecipientBits = 0x1f;
constexpr unsigned Packet = carl::usb::Transport::PacketBytes;
#if defined(CARLOSC_USB_CDC)
constexpr char SerialPrefix[] = "m45software.com:CarlOSC-";
constexpr uint8_t NotifyIn = 0x82;
constexpr uint8_t LastInterface = 1;
constexpr uint8_t DefaultLineCoding[]{0x00, 0xc2, 0x01, 0, 0, 0, 8}; // 115200, 8N1.
uint8_t lineCoding[sizeof DefaultLineCoding];
bool receivingLineCoding;
#else
constexpr char SerialPrefix[] = "";
constexpr uint8_t LastInterface = 0;
enum class Split : uint8_t { None, AbortOut, AbortIn, Clear };
enum TmcStatus : uint8_t { Success = 1, Pending = 2, TransferIdle = 0x81, NoSplit = 0x82, SplitBusy = 0x83 };
#endif
constexpr unsigned SerialPrefixLength = sizeof SerialPrefix - 1;
constexpr unsigned UidWords = 3;
constexpr unsigned SerialDescriptorBytes = 2 + (SerialPrefixLength + UidWords * 8) * 2;

// Keep the controller state in startup-cleared AXI SRAM to preserve DTCM for the stack.
PCD_HandleTypeDef pcd __attribute__((section(".usb_state"))){};
USBD_HandleTypeDef device __attribute__((section(".usb_state"))){};
alignas(4) uint8_t rx[Packet], tx[Packet], control[24], stringBuffer[std::max(64u, SerialDescriptorBytes)];
alignas(4) uint8_t setupPacket[8];
bool setupPending;
volatile bool configured, resetPending, rxReady, rxArmed, rxHalted, txBusy, txWake;
volatile bool waitFault;
#if !defined(CARLOSC_USB_CDC)
volatile bool splitWork, splitDone;
volatile Split split;
uint32_t splitCount;
carl::UsbTmc::Status snapshot{};
#endif
volatile uint32_t session;
unsigned rxCount;
enum class InitPhase { Idle, Clock, DeviceMode };
InitPhase initPhase;
uint32_t initStarted;

struct UsbInterruptLock {
    // Only the USB ISR shares this state with the foreground. Leave the ADC,
    // meter UART, key timer and display interrupts active during packet work.
    const bool enabled = NVIC_GetEnableIRQ(OTG_HS_IRQn);
    UsbInterruptLock() { NVIC_DisableIRQ(OTG_HS_IRQn); }
    ~UsbInterruptLock() {
        if (enabled) NVIC_EnableIRQ(OTG_HS_IRQn);
    }
};

USBD_StatusTypeDef result(HAL_StatusTypeDef value) {
    if (value == HAL_OK) return USBD_OK;
    if (value == HAL_BUSY) return USBD_BUSY;
    return USBD_FAIL;
}

bool hasEndpoint(uint8_t address) {
#if defined(CARLOSC_USB_CDC)
    if (address == NotifyIn) return true;
#endif
    return address == ControlOut || address == ControlIn || address == BulkOut || address == BulkIn;
}

void newSession(bool running) {
    configured = running;
    rxReady = rxArmed = rxHalted = txBusy = txWake = false;
#if defined(CARLOSC_USB_CDC)
    std::memcpy(lineCoding, DefaultLineCoding, sizeof lineCoding);
    receivingLineCoding = false;
#else
    split = Split::None;
    splitWork = splitDone = false;
    snapshot = {};
#endif
    ++session;
    resetPending = true;
}

uint8_t configDescriptor[] = {
#if defined(CARLOSC_USB_CDC)
    9, 2, 67, 0, 2, 1, 0, 0xc0, 50,
    9, 4, 0, 0, 1, 2, 2, 1, 0,          // CDC control interface.
    5, 0x24, 0, 0x10, 0x01,             // CDC 1.10.
    5, 0x24, 1, 0, 1,                   // Call management and data interface.
    4, 0x24, 2, 2,                      // Line coding and control-line state.
    5, 0x24, 6, 0, 1,                   // Union of control and data interfaces.
    7, 5, NotifyIn, 3, 8, 0, 16,
    9, 4, 1, 0, 2, 0x0a, 0, 0, 0,       // CDC data interface.
#else
    9, 2, 32, 0, 1, 1, 0, 0xc0, 50,
    9, 4, 0, 0, 2, 0xfe, 3, 0, 0,
#endif
    7, 5, BulkOut, 2, Packet, 0, 0,
    7, 5, BulkIn, 2, Packet, 0, 0
};
#if defined(CARLOSC_USB_CDC)
static_assert(sizeof configDescriptor == 67);
uint8_t deviceDescriptor[] = {18, 1, 0, 2, 2, 0, 0, 64, 0x83, 4, 0x40, 0x57, 1, 2, 1, 2, 3, 1};
constexpr char Product[] = "CarlOSC ZT703S USB Serial", Interface[] = "CDC-ACM";
#else
static_assert(sizeof configDescriptor == 32);
uint8_t deviceDescriptor[] = {18, 1, 0, 2, 0, 0, 0, 64, 0x83, 4, 0x2a, 0x57, 1, 2, 1, 2, 3, 1};
constexpr char Product[] = "CarlOSC ZT703S USBTMC", Interface[] = "USBTMC";
#endif
uint8_t language[] = {4, 3, 9, 4};

uint8_t *configuration(uint16_t *length) { *length = sizeof configDescriptor; return configDescriptor; }
uint8_t *descriptor(USBD_SpeedTypeDef, uint16_t *length) {
    *length = sizeof deviceDescriptor;
    return deviceDescriptor;
}
uint8_t *languages(USBD_SpeedTypeDef, uint16_t *length) { *length = sizeof language; return language; }
uint8_t *string(const char *text, uint16_t *length) {
    USBD_GetString(reinterpret_cast<uint8_t *>(const_cast<char *>(text)), stringBuffer, length);
    return stringBuffer;
}
uint8_t *manufacturer(USBD_SpeedTypeDef, uint16_t *length) { return string("CarlOSC", length); }
uint8_t *product(USBD_SpeedTypeDef, uint16_t *length) {
    return string(Product, length);
}
uint8_t *serial(USBD_SpeedTypeDef, uint16_t *length) {
    constexpr char Digits[] = "0123456789ABCDEF";
    static_assert(SerialDescriptorBytes <= 255);
    for (unsigned i = 0; i < SerialPrefixLength; ++i) {
        stringBuffer[2 + i * 2] = static_cast<uint8_t>(SerialPrefix[i]);
        stringBuffer[3 + i * 2] = 0;
    }
    const auto *const id = reinterpret_cast<const volatile uint32_t *>(UID_BASE);
    auto *character = stringBuffer + SerialDescriptorBytes;
    for (unsigned word = UidWords; word != 0; --word) {
        uint32_t value = id[word - 1];
        for (unsigned digit = 0; digit < 8; ++digit) {
            *--character = 0;
            *--character = Digits[value & 0xf];
            value >>= 4;
        }
    }
    stringBuffer[0] = SerialDescriptorBytes;
    stringBuffer[1] = USB_DESC_TYPE_STRING;
    *length = SerialDescriptorBytes;
    return stringBuffer;
}
uint8_t *interface(USBD_SpeedTypeDef, uint16_t *length) {
    return string(Interface, length);
}

USBD_DescriptorsTypeDef descriptors{descriptor, languages, manufacturer, product, serial, interface, interface};

uint8_t initializeClass(USBD_HandleTypeDef *dev, uint8_t) {
    if (USBD_LL_OpenEP(dev, BulkOut, USBD_EP_TYPE_BULK, Packet) != USBD_OK) return USBD_FAIL;
    if (USBD_LL_OpenEP(dev, BulkIn, USBD_EP_TYPE_BULK, Packet) != USBD_OK) {
        USBD_LL_CloseEP(dev, BulkOut);
        return USBD_FAIL;
    }
    dev->ep_out[1].is_used = dev->ep_in[1].is_used = 1;
#if defined(CARLOSC_USB_CDC)
    if (USBD_LL_OpenEP(dev, NotifyIn, USBD_EP_TYPE_INTR, 8) != USBD_OK) {
        USBD_LL_CloseEP(dev, BulkOut);
        USBD_LL_CloseEP(dev, BulkIn);
        dev->ep_out[1].is_used = dev->ep_in[1].is_used = 0;
        return USBD_FAIL;
    }
    dev->ep_in[2].is_used = 1;
#endif
    newSession(true);
    return USBD_OK;
}

uint8_t deinitializeClass(USBD_HandleTypeDef *dev, uint8_t) {
    newSession(false);
    USBD_LL_CloseEP(dev, BulkOut);
    USBD_LL_CloseEP(dev, BulkIn);
    dev->ep_out[1].is_used = dev->ep_in[1].is_used = 0;
#if defined(CARLOSC_USB_CDC)
    USBD_LL_CloseEP(dev, NotifyIn);
    dev->ep_in[2].is_used = 0;
#endif
    return USBD_OK;
}

#if !defined(CARLOSC_USB_CDC)
bool splitPending() { return split != Split::None && !splitDone; }

uint8_t initiate(Split operation, uint8_t tag) {
    if (splitPending()) return SplitBusy;
    const bool out = operation == Split::AbortOut;
    if (operation != Split::Clear) {
        const auto active = out ? snapshot.outActive : snapshot.inActive || txBusy;
        const auto last = out ? snapshot.outTag : snapshot.inTag;
        if (!active || tag != last) return TransferIdle;
    }
    if (operation != Split::AbortIn) {
        rxHalted = true;
        USBD_LL_StallEP(&device, BulkOut);
    }
    split = operation;
    splitWork = true;
    splitDone = false;
    return Success;
}

uint8_t checkSplit(Split operation) {
    if (split != operation) return NoSplit;
    if (!splitDone) return Pending;
    split = Split::None;
    return Success;
}
#endif

uint8_t classSetup(USBD_HandleTypeDef *dev, USBD_SetupReqTypedef *req) {
    std::memset(control, 0, sizeof control);
    const auto send = [&](unsigned size) -> uint8_t {
        return USBD_CtlSendData(dev, control, req->wLength < size ? req->wLength : size);
    };
    if (req->wIndex <= LastInterface && !req->wValue) {
        if (req->bmRequest == 0x81 && req->bRequest == USB_REQ_GET_INTERFACE && req->wLength == 1)
            return send(1);
        if (req->bmRequest == 0x01 && req->bRequest == USB_REQ_SET_INTERFACE && !req->wLength)
            return USBD_OK;
        if (req->bmRequest == 0x81 && req->bRequest == USB_REQ_GET_STATUS && req->wLength == 2)
            return send(2);
    }
#if defined(CARLOSC_USB_CDC)
    if (!req->wIndex) {
        if (req->bmRequest == 0x21 && req->bRequest == 0x20 && !req->wValue && req->wLength == sizeof lineCoding) {
            receivingLineCoding = true;
            return USBD_CtlPrepareRx(dev, control, sizeof lineCoding);
        }
        if (req->bmRequest == 0xa1 && req->bRequest == 0x21 && !req->wValue && req->wLength == sizeof lineCoding) {
            std::memcpy(control, lineCoding, sizeof lineCoding);
            return send(sizeof lineCoding);
        }
        if (req->bmRequest == 0x21 && req->bRequest == 0x22 && !req->wLength && !(req->wValue & ~3u)) return USBD_OK;
    }
    if (req->bmRequest == 0x02 && req->bRequest == USB_REQ_CLEAR_FEATURE &&
        !req->wValue && !req->wLength && req->wIndex == BulkOut) {
        rxHalted = rxArmed = false;
        return USBD_OK;
    }
#else
    if (req->bmRequest == 0x02 && req->bRequest == USB_REQ_CLEAR_FEATURE &&
        !req->wValue && !req->wLength && req->wIndex == BulkOut) {
        rxHalted = rxArmed = false;
        if (!splitPending()) {
            split = Split::AbortOut;
            splitWork = true;
            splitDone = false;
        }
        return USBD_OK;
    }
    if (req->bmRequest == 0xa1 && !req->wValue && !req->wIndex && req->wLength) {
        if (req->bRequest == 7) {
            control[0] = splitPending() ? SplitBusy : Success;
            control[3] = 1; // USBTMC 1.00, with no optional capabilities.
            return send(24);
        }
        if (req->bRequest == 5) {
            control[0] = initiate(Split::Clear, 0);
            return send(1);
        }
        if (req->bRequest == 6) {
            control[0] = checkSplit(Split::Clear);
            control[1] = txBusy || snapshot.inActive;
            return send(2);
        }
    }
    if (req->bmRequest == 0xa2 && req->wLength) {
        const bool out = req->wIndex == BulkOut && (req->bRequest == 1 || req->bRequest == 2);
        const bool in = req->wIndex == BulkIn && (req->bRequest == 3 || req->bRequest == 4);
        const auto operation = out ? Split::AbortOut : Split::AbortIn;
        if (out || in) {
            if ((req->bRequest & 1) && req->wValue < 256) {
                control[0] = initiate(operation, uint8_t(req->wValue));
                control[1] = out ? snapshot.outTag : snapshot.inTag;
                return send(2);
            }
            if (!(req->bRequest & 1) && !req->wValue) {
                control[0] = checkSplit(operation);
                if (in) control[1] = txBusy || snapshot.inActive;
                if (control[0] == Success)
                    for (unsigned i = 0; i < 4; ++i) control[4 + i] = uint8_t(splitCount >> (8 * i));
                return send(8);
            }
        }
    }
#endif
    USBD_CtlError(dev, req);
    return USBD_FAIL;
}

uint8_t received(USBD_HandleTypeDef *dev, uint8_t ep) {
    if (ep == 1) {
        rxArmed = false;
        if (!rxHalted) {
            rxCount = USBD_LL_GetRxDataSize(dev, 1);
            rxReady = true;
        }
    }
    return USBD_OK;
}

uint8_t sent(USBD_HandleTypeDef *, uint8_t ep) {
    if (ep == 1) {
        txBusy = false;
        txWake = true;
    }
    return USBD_OK;
}

#if defined(CARLOSC_USB_CDC)
uint8_t controlReceived(USBD_HandleTypeDef *) {
    if (receivingLineCoding) std::memcpy(lineCoding, control, sizeof lineCoding);
    receivingLineCoding = false;
    return USBD_OK;
}
#else
constexpr auto controlReceived = nullptr;
#endif

USBD_ClassTypeDef instrumentClass{
    initializeClass, deinitializeClass, classSetup, nullptr, controlReceived,
    sent, received, nullptr, nullptr, nullptr, configuration, configuration, nullptr, nullptr
};
}

extern "C" USBD_StatusTypeDef USBD_LL_Init(USBD_HandleTypeDef *dev) {
    pcd.pData = dev;
    dev->pData = &pcd;
    if (const auto status = HAL_PCD_InitDevice(&pcd); status != HAL_OK) return result(status);

    // FIFO sizes are in 32-bit words. Reserve shared RX space for setup,
    // status and OUT packets. The class queues one packet at a time per IN endpoint.
    constexpr uint16_t ReceiveWords = 128;
    constexpr uint16_t FullSpeedPacketWords = Packet / sizeof(uint32_t);
    if (HAL_PCDEx_SetRxFiFo(&pcd, ReceiveWords) != HAL_OK) return USBD_FAIL;
    const uint16_t transmitWords[]{2 * FullSpeedPacketWords, 4 * FullSpeedPacketWords,
#if defined(CARLOSC_USB_CDC)
        16, // Hardware minimum for the notification endpoint.
#endif
    };
    for (unsigned fifo = 0; fifo < sizeof transmitWords / sizeof transmitWords[0]; ++fifo) {
        if (HAL_PCDEx_SetTxFiFo(&pcd, fifo, transmitWords[fifo]) != HAL_OK) return USBD_FAIL;
    }
    return USBD_OK;
}

extern "C" USBD_StatusTypeDef USBD_LL_DeInit(USBD_HandleTypeDef *) { return result(HAL_PCD_DeInit(&pcd)); }
extern "C" USBD_StatusTypeDef USBD_LL_Start(USBD_HandleTypeDef *) { return result(HAL_PCD_Start(&pcd)); }
extern "C" USBD_StatusTypeDef USBD_LL_Stop(USBD_HandleTypeDef *) { return result(HAL_PCD_Stop(&pcd)); }
extern "C" USBD_StatusTypeDef USBD_LL_OpenEP(USBD_HandleTypeDef *, uint8_t ep, uint8_t type, uint16_t size) {
    return result(HAL_PCD_EP_Open(&pcd, ep, size, type));
}
extern "C" USBD_StatusTypeDef USBD_LL_CloseEP(USBD_HandleTypeDef *, uint8_t ep) { return result(HAL_PCD_EP_Close(&pcd, ep)); }
extern "C" USBD_StatusTypeDef USBD_LL_FlushEP(USBD_HandleTypeDef *, uint8_t ep) { return result(HAL_PCD_EP_Flush(&pcd, ep)); }
extern "C" USBD_StatusTypeDef USBD_LL_StallEP(USBD_HandleTypeDef *, uint8_t ep) { return result(HAL_PCD_EP_SetStall(&pcd, ep)); }
extern "C" USBD_StatusTypeDef USBD_LL_ClearStallEP(USBD_HandleTypeDef *, uint8_t ep) { return result(HAL_PCD_EP_ClrStall(&pcd, ep)); }
extern "C" uint8_t USBD_LL_IsStallEP(USBD_HandleTypeDef *, uint8_t ep) {
    return ep & 0x80 ? pcd.IN_ep[ep & 0x7f].is_stall : pcd.OUT_ep[ep & 0x7f].is_stall;
}
extern "C" USBD_StatusTypeDef USBD_LL_SetUSBAddress(USBD_HandleTypeDef *, uint8_t address) {
    return result(HAL_PCD_SetAddress(&pcd, address));
}
extern "C" USBD_StatusTypeDef USBD_LL_Transmit(USBD_HandleTypeDef *, uint8_t ep, uint8_t *data, uint32_t size) {
    return result(HAL_PCD_EP_Transmit(&pcd, ep, data, size));
}
extern "C" USBD_StatusTypeDef USBD_LL_PrepareReceive(USBD_HandleTypeDef *, uint8_t ep, uint8_t *data, uint32_t size) {
    return result(HAL_PCD_EP_Receive(&pcd, ep, data, size));
}
extern "C" uint32_t USBD_LL_GetRxDataSize(USBD_HandleTypeDef *, uint8_t ep) { return HAL_PCD_EP_GetRxCount(&pcd, ep); }
extern "C" void USBD_LL_Delay(uint32_t ms) { HAL_Delay(ms); }

extern "C" void HAL_PCD_SetupStageCallback(PCD_HandleTypeDef *handle) {
    // Defer dispatch until the HAL has acknowledged completions from the old
    // control transfer. Those completions must never advance the new request.
    std::memcpy(setupPacket, handle->Setup, sizeof setupPacket);
    setupPending = true;
}
extern "C" void HAL_PCD_DataInStageCallback(PCD_HandleTypeDef *handle, uint8_t ep) {
    if (ep || !setupPending) USBD_LL_DataInStage(&device, ep, handle->IN_ep[ep].xfer_buff);
}
extern "C" void HAL_PCD_DataOutStageCallback(PCD_HandleTypeDef *handle, uint8_t ep) {
    if (ep || !setupPending) USBD_LL_DataOutStage(&device, ep, handle->OUT_ep[ep].xfer_buff);
}
extern "C" void HAL_PCD_ResetCallback(PCD_HandleTypeDef *) {
    setupPending = false;
    newSession(false);
    USBD_LL_SetSpeed(&device, USBD_SPEED_FULL);
    USBD_LL_Reset(&device);
}
extern "C" void HAL_PCD_SuspendCallback(PCD_HandleTypeDef *) { USBD_LL_Suspend(&device); }
extern "C" void HAL_PCD_ResumeCallback(PCD_HandleTypeDef *) { USBD_LL_Resume(&device); }
extern "C" void HAL_PCD_ConnectCallback(PCD_HandleTypeDef *) { USBD_LL_DevConnected(&device); }
extern "C" void HAL_PCD_DisconnectCallback(PCD_HandleTypeDef *) {
    setupPending = false;
    newSession(false);
    USBD_LL_DevDisconnected(&device);
}
extern "C" void OTG_HS_IRQHandler() {
    HAL_PCD_IRQHandler(&pcd);
    if (!setupPending) return;
    setupPending = false;
    if (waitFault) return;
#if defined(CARLOSC_USB_CDC)
    receivingLineCoding = false;
#endif
    // Drop queued bytes from an abandoned control-IN transfer before arming EP0.
    auto *const registers = reinterpret_cast<USB_OTG_DeviceTypeDef *>(USB1_OTG_HS_PERIPH_BASE + USB_OTG_DEVICE_BASE);
    registers->DIEPEMPMSK &= ~1u;
    if (HAL_PCD_EP_Flush(&pcd, ControlIn) != HAL_OK) return;
    if ((setupPacket[0] & RecipientBits) == USB_REQ_RECIPIENT_ENDPOINT &&
        (setupPacket[5] || !hasEndpoint(setupPacket[4]))) {
        USBD_CtlError(&device, &device.request);
        return;
    }
    USBD_LL_SetupStage(&device, setupPacket);
}

extern "C" void HAL_USB_Timeout() {
    waitFault = true;
    // The foreground owns session cleanup and restart. Stop further USB interrupts here.
    USB1_OTG_HS->GAHBCFG &= ~USB_OTG_GAHBCFG_GINT;
    __DSB();
}

namespace carl::usb {
bool connected() { return configured && !resetPending && !waitFault; }
bool faulted() { return waitFault; }

void disconnect() {
    NVIC_DisableIRQ(OTG_HS_IRQn);
    auto *const registers = reinterpret_cast<USB_OTG_DeviceTypeDef *>(USB1_OTG_HS_PERIPH_BASE + USB_OTG_DEVICE_BASE);
    registers->DCTL |= USB_OTG_DCTL_SDIS;
    USB1_OTG_HS->GAHBCFG &= ~USB_OTG_GAHBCFG_GINT;
    __DSB();
}

unsigned frameNumber() {
    auto *const registers = reinterpret_cast<const USB_OTG_DeviceTypeDef *>(USB1_OTG_HS_PERIPH_BASE + USB_OTG_DEVICE_BASE);
    return (registers->DSTS & USB_OTG_DSTS_FNSOF) >> USB_OTG_DSTS_FNSOF_Pos;
}

void powerDown() {
    initPhase = InitPhase::Idle;
    NVIC_DisableIRQ(OTG_HS_IRQn);
    if (RCC->AHB1ENR & RCC_AHB1ENR_USB1OTGHSEN) {
        disconnect();
        RCC->AHB1RSTR |= RCC_AHB1RSTR_USB1OTGHSRST;
        __DSB();
        RCC->AHB1RSTR &= ~RCC_AHB1RSTR_USB1OTGHSRST;
        RCC->AHB1ENR &= ~RCC_AHB1ENR_USB1OTGHSEN;
    }
    NVIC_ClearPendingIRQ(OTG_HS_IRQn);
    if (RCC->APB1HENR & RCC_APB1HENR_CRSEN) {
        CRS->CR &= ~(CRS_CR_CEN | CRS_CR_AUTOTRIMEN);
        RCC->APB1HENR &= ~RCC_APB1HENR_CRSEN;
    }
    RCC->CR &= ~RCC_CR_HSI48ON;
    newSession(false);
    waitFault = false;
}

void beginPrepare() {
    RCC->CR |= RCC_CR_HSI48ON;
    PWR->CR3 |= PWR_CR3_USB33DEN;
    initStarted = HAL_GetTick();
    initPhase = InitPhase::Clock;
}

static bool startCore() {
    // RM0455 section 9. Reset defaults select USB SOF at 1 kHz, with
    // 48,000 HSI48 cycles per frame and the reset trim value.
    RCC->APB1HENR |= RCC_APB1HENR_CRSEN;
    RCC->APB1HLPENR |= RCC_APB1HLPENR_CRSLPEN;
    RCC->APB1HRSTR |= RCC_APB1HRSTR_CRSRST;
    __DSB();
    RCC->APB1HRSTR &= ~RCC_APB1HRSTR_CRSRST;
    __DSB();
    CRS->CR |= CRS_CR_AUTOTRIMEN | CRS_CR_CEN;
    RCC->CDCCIP2R |= RCC_CDCCIP2R_USBSEL;
    RCC->AHB1ENR |= RCC_AHB1ENR_USB1OTGHSEN;
    RCC->AHB1LPENR |= RCC_AHB1LPENR_USB1OTGHSLPEN;
    __DSB();
    auto *const registers = reinterpret_cast<USB_OTG_DeviceTypeDef *>(USB1_OTG_HS_PERIPH_BASE + USB_OTG_DEVICE_BASE);
    registers->DCTL |= USB_OTG_DCTL_SDIS;
    RCC->AHB1RSTR |= RCC_AHB1RSTR_USB1OTGHSRST;
    __DSB();
    RCC->AHB1RSTR &= ~RCC_AHB1RSTR_USB1OTGHSRST;
    constexpr uint32_t pins = (3u << 22) | (3u << 24);
    GPIOA->MODER = (GPIOA->MODER & ~pins) | (2u << 22) | (2u << 24);
    GPIOA->PUPDR &= ~pins;
    GPIOA->OSPEEDR |= pins;
    GPIOA->OTYPER &= ~((1u << 11) | (1u << 12));
    GPIOA->AFR[1] = (GPIOA->AFR[1] & ~(0xffu << 12)) | (0xaau << 12);

    // The class uses static buffers. Rebuild the HAL and device state after a controller reset.
    pcd = {};
    device = {};
    pcd.Instance = USB1_OTG_HS;
    pcd.Init.dev_endpoints = 9;
    pcd.Init.speed = PCD_SPEED_FULL;
    pcd.Init.phy_itface = PCD_PHY_EMBEDDED;
    pcd.Init.ep0_mps = EP_MPS_64;
    if (HAL_PCD_InitCore(&pcd) != HAL_OK) return false;
    USB1_OTG_HS->GUSBCFG = (USB1_OTG_HS->GUSBCFG & ~USB_OTG_GUSBCFG_FHMOD) | USB_OTG_GUSBCFG_FDMOD;
    return true;
}

Prepare pollPrepare() {
    const auto elapsed = HAL_GetTick() - initStarted;
    if (initPhase == InitPhase::Clock) {
        if (!(RCC->CR & RCC_CR_HSI48RDY) || !(PWR->CR3 & PWR_CR3_USB33RDY))
            return elapsed < 10 ? Prepare::Pending : Prepare::Failed;
        if (!startCore()) return Prepare::Failed;
        initStarted = HAL_GetTick();
        initPhase = InitPhase::DeviceMode;
        return Prepare::Pending;
    }
    if (initPhase != InitPhase::DeviceMode) return Prepare::Failed;
    // Keep the HAL's settling interval, but give the foreground time to draw and service inputs.
    if (elapsed < 10) return Prepare::Pending;
    if (USB_GetMode(USB1_OTG_HS) != USB_DEVICE_MODE)
        return elapsed < HAL_USB_CURRENT_MODE_MAX_DELAY_MS ? Prepare::Pending : Prepare::Failed;
    initPhase = InitPhase::Idle;
    if (USBD_Init(&device, &descriptors, 0) != USBD_OK) return Prepare::Failed;
    if (USBD_RegisterClass(&device, &instrumentClass) != USBD_OK) return Prepare::Failed;
    return Prepare::Ready;
}

bool attach() {
    if (USBD_Start(&device) != USBD_OK) {
        disconnect();
        return false;
    }
    NVIC_ClearPendingIRQ(OTG_HS_IRQn);
    NVIC_SetPriority(OTG_HS_IRQn, 4);
    NVIC_EnableIRQ(OTG_HS_IRQn);
    return true;
}

bool pending(const Transport &transport) {
#if !defined(CARLOSC_USB_CDC)
    if (splitWork) return true;
#endif
    return resetPending || rxReady || txWake || (configured && !txBusy && transport.wantsWork());
}

void service(Transport &transport) {
    if (waitFault || (!configured && !resetPending)) return;
    uint8_t data[Packet];
    unsigned receivedBytes = 0;
    bool received = false, reset = false;
    uint32_t generation;
#if !defined(CARLOSC_USB_CDC)
    Split operation = Split::None;
#endif
    {
        UsbInterruptLock lock;
        generation = session;
        reset = resetPending;
        resetPending = false;
        txWake = false;
#if defined(CARLOSC_USB_CDC)
        constexpr bool splitTransfer = false;
#else
        if (splitWork) {
            operation = split;
            if (operation != Split::AbortIn) rxReady = false;
        }
        const bool splitTransfer = operation != Split::None;
#endif
        // EP1 remains unarmed until its completed packet has been copied.
        if (configured && rxReady && !rxHalted && !splitTransfer) {
            received = true;
            receivedBytes = rxCount;
            if (receivedBytes <= Packet) std::memcpy(data, rx, receivedBytes);
            rxReady = false;
        }
    }

    if (reset) transport.reset();
#if !defined(CARLOSC_USB_CDC)
    uint32_t transferred = 0;
    if (operation != Split::None) {
        const auto before = transport.status();
        transferred = operation == Split::AbortOut ? before.outBytes : before.inBytes;
        if (operation == Split::Clear) transport.clear();
        else if (operation == Split::AbortOut) transport.abortOut();
        else transport.abortIn();
    }
#endif
    const bool valid = transport.poll(HAL_GetTick()) &&
        (!received || (receivedBytes <= Packet && transport.receive(data, receivedBytes)));

    UsbInterruptLock lock;
    if (waitFault || generation != session || !configured) return;
#if !defined(CARLOSC_USB_CDC)
    snapshot = transport.status();
    if (operation != Split::None) {
        splitCount = transferred;
        splitWork = false;
        splitDone = true;
    }
#endif
    if (!valid && !rxHalted) {
        rxHalted = true;
        USBD_LL_StallEP(&device, BulkOut);
    }
#if !defined(CARLOSC_USB_CDC)
    if (splitWork) return;
#endif
    if (!rxHalted && !rxArmed && !rxReady && transport.acceptsOut())
        rxArmed = USBD_LL_PrepareReceive(&device, BulkOut, rx, Packet) == USBD_OK;
    if (!txBusy) {
        unsigned size;
        if (transport.readPacket(tx, size))
            txBusy = USBD_LL_Transmit(&device, BulkIn, tx, size) == USBD_OK;
#if !defined(CARLOSC_USB_CDC)
        snapshot = transport.status();
#endif
    }
}
}
