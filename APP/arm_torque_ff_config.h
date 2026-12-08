#ifndef ARM_TORQUE_FF_CONFIG_H
#define ARM_TORQUE_FF_CONFIG_H

/*
 * PC position-command torque feed-forward configuration.
 * Values are motor-side N.m, ordered J1 through J6. Joint 7 is always zero.
 * Keep the gate and all limits at zero until values are validated for the
 * installed motors and transmissions.
 */
#ifndef PC_TORQUE_FF_ENABLE
#define PC_TORQUE_FF_ENABLE 0U
#endif

#ifndef PC_TORQUE_FF_LIMITS_NM
#define PC_TORQUE_FF_LIMITS_NM {0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f}
#endif

#ifndef PC_TORQUE_FF_SLEW_LIMITS_NM_S
#define PC_TORQUE_FF_SLEW_LIMITS_NM_S {0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f}
#endif

#if (PC_TORQUE_FF_ENABLE != 0U) && (PC_TORQUE_FF_ENABLE != 1U)
#error "PC_TORQUE_FF_ENABLE must be 0U or 1U"
#endif

#endif /* ARM_TORQUE_FF_CONFIG_H */
