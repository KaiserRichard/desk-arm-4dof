/*
 * ARM_A5 application: one 1 kHz tick = drain host bytes -> commands ->
 * safety FSM -> trajectory -> control -> torque + telemetry bytes.
 * Identical code runs in the STM32H723 main loop and in the host FIL library.
 */
#ifndef ARM_APP_H
#define ARM_APP_H

#include "arm_config.h"
#include "arm_ctrl.h"
#include "arm_dyn.h"
#include "arm_proto.h"
#include "arm_safety.h"
#include "arm_traj.h"
#include "usb_link.h"

#include <stddef.h>
#include <stdint.h>

#define ARM_APP_RX_RING 2048u
#define ARM_APP_TX_BUF  2048u

typedef struct {
    float   q[ARM_NJ];
    float   qd[ARM_NJ];
    uint8_t meas_valid;
    uint8_t estop_open;
} ArmSensors;

typedef struct {
    float   tau[ARM_NJ];
    uint8_t torque_enable;
    uint8_t state;
    uint8_t reason;
} ArmOutputs;

typedef struct {
    ArmConfig       cfg;
    ArmDynModel     dyn;
    ArmCtrlMode     mode;
    ArmSafety       safety;
    ArmTraj         traj;
    UsbLinkRxParser rx;
    uint8_t         rx_ring[ARM_APP_RX_RING];
    uint32_t        rx_head;
    uint32_t        rx_tail;
    uint32_t        rx_dropped;
    uint8_t         tx_buf[ARM_APP_TX_BUF];
    size_t          tx_len;
    uint32_t        tx_dropped;
    uint32_t        tx_seq;
    uint32_t        now_ms;
    uint32_t        last_host_ms;
    uint8_t         host_seen;
    uint8_t         req_arm;
    uint8_t         req_disarm;
    uint8_t         req_home;
    uint8_t         req_stop;
    uint8_t         req_reset;
    uint8_t         status_req;
    uint8_t         ctrl_nonfinite;
    uint32_t        sat_ms;
    uint32_t        last_seq;
    uint8_t         last_ack_code;
    uint8_t         last_ack_msg;
    uint16_t        nack_count;
    uint32_t        frames_ok;
    ArmSensors      last_sensors;
    float           last_tau[ARM_NJ];
    float           last_q_ref[ARM_NJ];
} ArmApp;

void arm_app_init(ArmApp *app, const ArmConfig *cfg, ArmCtrlMode mode);

/* Queue received wire bytes (USB-CDC or CAN tunnel). Safe from an ISR producer
 * when the tick is the only consumer (single-producer ring). */
void arm_app_rx_bytes(ArmApp *app, const uint8_t *data, size_t len);

/* One control period. */
void arm_app_tick(ArmApp *app, const ArmSensors *sens, ArmOutputs *out);

/* Move pending telemetry wire bytes out (returns count copied). */
size_t arm_app_tx_take(ArmApp *app, uint8_t *dst, size_t cap);

#endif /* ARM_APP_H */
