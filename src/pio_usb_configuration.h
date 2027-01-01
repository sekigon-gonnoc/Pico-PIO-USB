
#pragma once

typedef enum {
  PIO_USB_PINOUT_DPDM = 0,  // DM = DP+1
  PIO_USB_PINOUT_DMDP,      // DM = DP-1
} PIO_USB_PINOUT;

typedef struct {
    uint8_t pin_dp;
    uint8_t pio_tx_num;
    uint8_t sm_tx;
    uint8_t tx_ch;
    uint8_t pio_rx_num;
    uint8_t sm_rx;
    uint8_t sm_eop;
    void* alarm_pool;
    int8_t debug_pin_rx;
    int8_t debug_pin_eop;
    bool skip_alarm_pool;
    PIO_USB_PINOUT pinout;
} pio_usb_configuration_t;

#ifndef PIO_USB_DP_PIN_DEFAULT
#define PIO_USB_DP_PIN_DEFAULT 0
#endif

#define PIO_USB_TX_DEFAULT 0
#define PIO_SM_USB_TX_DEFAULT 0
#define PIO_USB_DMA_TX_DEFAULT 0

#define PIO_USB_RX_DEFAULT 0
#define PIO_SM_USB_RX_DEFAULT 1
#define PIO_SM_USB_EOP_DEFAULT 2

#define PIO_USB_DEBUG_PIN_NONE (-1)

#define PIO_USB_DEFAULT_CONFIG                                             \
  {                                                                        \
    PIO_USB_DP_PIN_DEFAULT, PIO_USB_TX_DEFAULT, PIO_SM_USB_TX_DEFAULT,     \
        PIO_USB_DMA_TX_DEFAULT, PIO_USB_RX_DEFAULT, PIO_SM_USB_RX_DEFAULT, \
        PIO_SM_USB_EOP_DEFAULT, NULL, PIO_USB_DEBUG_PIN_NONE,              \
        PIO_USB_DEBUG_PIN_NONE, false, PIO_USB_PINOUT_DPDM                 \
  }

#define PIO_USB_EP_POOL_CNT 32
#define PIO_USB_DEV_EP_CNT 16
#define PIO_USB_DEVICE_CNT 4
#define PIO_USB_HUB_PORT_CNT 8
#define PIO_USB_ROOT_PORT_CNT 2

#define PIO_USB_EP_SIZE 64

// Host support for full-speed isochronous endpoints.
// With a ring, one endpoint owns it from its first transfer until it is
// closed or its device stops sending for 32 frames; a transfer on another
// isochronous IN endpoint meanwhile fails. Transfer buffers should hold a
// packet plus its 2-byte record header.
#ifndef PIO_USB_ISO_RING_SIZE
#define PIO_USB_ISO_RING_SIZE 0
#endif
#ifndef PIO_USB_HOST_ISOCHRONOUS
#define PIO_USB_HOST_ISOCHRONOUS (PIO_USB_ISO_RING_SIZE > 0)
#endif
#if PIO_USB_ISO_RING_SIZE && !PIO_USB_HOST_ISOCHRONOUS
#error "PIO_USB_ISO_RING_SIZE needs PIO_USB_HOST_ISOCHRONOUS"
#endif

// Cap host playback packets to limit per-endpoint TX buffer growth.
#if PIO_USB_HOST_ISOCHRONOUS
#define PIO_USB_TX_MAX_PACKET_SIZE 256
#else
#define PIO_USB_TX_MAX_PACKET_SIZE PIO_USB_EP_SIZE
#endif

// RX packet buffer: SYNC + PID + data + CRC16. Full speed isochronous
// packets carry up to 1023 bytes of data.
#ifndef PIO_USB_RX_BUFFER_SIZE
#if PIO_USB_HOST_ISOCHRONOUS
#define PIO_USB_RX_BUFFER_SIZE 1028
#else
#define PIO_USB_RX_BUFFER_SIZE 128
#endif
#endif
