#include "cmsis_os.h"
#include "freertos_vars.h"
#include "can_callbacks.h"
#include "z_main.h"
#include "iwdg.h"
#include "Component/control_params.hpp"
#include <cmath>
#include <optional>

namespace {
constexpr uint32_t kCanTxBudgetUs = 400;

bool build_wheel_command(Robot& robot, uint8_t index, bool safe_output, can_Message_t& out_msg) {
    if (index >= 4) return false;
    auto* motor = robot.wheel_motors[index];
    if (!motor->torque_mode_configured()) {
        motor->build_set_torque_mode_msg(out_msg);
        return true;
    }
    out_msg.id = motor->command_can_id();
    out_msg.isExt = false;
    out_msg.rtr = false;
    out_msg.len = 8;
    const auto torque = motor->torque_ff_cmd_input_port()->any();
    // The shared controller owns all feedback and torque limiting.
    motor->pack_torque_data(safe_output ? 0.f : torque.value_or(0.f), out_msg.buf);
    return true;
}
} // namespace

// Dribbler CAN debug (defined in dribbler_zfoc.cpp)
extern volatile uint32_t dribbler_can_cmd_id_debug;
extern volatile float dribbler_can_torque_debug;
extern volatile float dribbler_can_velocity_debug;

volatile uint32_t wait_us_debug = 0;
volatile uint32_t exec_time_us = 0;
volatile uint32_t tx_cmd_sent_count = 0;
volatile uint32_t tx_cmd_drop_count = 0;
volatile uint32_t ctrl_dt_us_debug = 0;

#if defined(KUN2_CONTROL_TIMING)
// Diagnostic-only wall-time measurements, including IRQ/preemption and mutex
// waits. TIM2 wraps every control period and cannot measure deadline overruns.
// Keep the debugger connected while collecting: it may disable DWT on detach.
struct ControlTimingMetric {
    uint64_t total_cycles;
    uint32_t samples;
    uint32_t last_cycles;
    uint32_t min_cycles;
    uint32_t max_cycles;
    uint32_t over_budget_count;
    uint32_t reserved;
};

struct ControlTimingStats {
    uint32_t version;
    uint32_t sequence;  // even and unchanged before/after a read = stable sample
    uint32_t clock_hz;
    uint32_t budget_cycles;
    ControlTimingMetric loop;
    ControlTimingMetric motion;
    ControlTimingMetric can;
    ControlTimingMetric period;
};

volatile ControlTimingStats ctrl_timing = {};

static void record_control_timing(volatile ControlTimingMetric& metric, uint32_t cycles) {
    metric.total_cycles += cycles;
    metric.last_cycles = cycles;
    if (metric.samples == 0 || cycles < metric.min_cycles) metric.min_cycles = cycles;
    if (cycles > metric.max_cycles) metric.max_cycles = cycles;
    if (cycles > ctrl_timing.budget_cycles) ++metric.over_budget_count;
    ++metric.samples;
}
#endif

void motor_init() {
    volatile uint8_t i;
    for (i = 0; i < 4; ++i) {
        can_Message_t msg;
        robot.wheel_motors[i]->build_set_torque_mode_msg(msg);
        can2_bus.send_message(msg);
        osDelay(20);
        robot.wheel_motors[i]->build_set_pmax_msg(MotorDMH3510::Parameter_t().pmax, msg);
        can2_bus.send_message(msg);
        osDelay(20);
        robot.wheel_motors[i]->build_enable_msg(msg);
        can2_bus.send_message(msg);
        osDelay(20);
        can_Message_t wheel_msg;
        if (build_wheel_command(robot, i, true, wheel_msg)) {
            can2_bus.send_message(wheel_msg);
        }
        osDelay(20);
    }
}

enum MotorRecoverState : uint8_t {
    kMotorNormal = 0,
    kMotorDisabledWait,
    kMotorClearErrorWait
};

extern "C" {

void StartCrtlTask(void *argument) {
    // Wait for system initialization
    osDelay(1500);

    // Configure pure torque mode and enable the motors.
    motor_init();

    robot.ensure_motion_engine(motion_now_us());

    uint32_t ctrl_start_tick = 0;
    uint32_t ctrl_end_tick = 0;
    uint32_t ctrl_last_time = 0;
    bool ctrl_first = true;
    uint8_t tx_rr_start = 0;

    MotorRecoverState motor_recover_state[4] = {kMotorNormal, kMotorNormal, kMotorNormal, kMotorNormal};
    uint32_t motor_recover_tick[4] = {0};

    // Dribbler runtime state tracking
    uint32_t last_heartbeat_count = 0;
    uint8_t last_dribbler_mode = 0;

#if defined(KUN2_CONTROL_TIMING)
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
    ctrl_timing.version = 1;
    ctrl_timing.clock_hz = SystemCoreClock;
    ctrl_timing.budget_cycles = static_cast<uint32_t>(
        static_cast<uint64_t>(SystemCoreClock) * TIM2_PERIOD_CLOCKS / 1000000u);
    uint32_t timing_previous_start = 0;
    bool timing_has_previous = false;
#endif

    for(;;) {
        if (osSemaphoreAcquire(sem_ctrl_triggerHandle, osWaitForever) == osOK) {
#if defined(KUN2_CONTROL_TIMING)
            const uint32_t timing_start = DWT->CYCCNT;
            uint32_t timing_motion = 0;
            uint32_t timing_can = 0;
#endif
            ctrl_start_tick = TIM2->CNT;

            const uint32_t ctrl_now = TIM13->CNT;
            const uint32_t ctrl_dt_us = ctrl_first ? TIM2_PERIOD_CLOCKS
                : ((ctrl_now >= ctrl_last_time) ? (ctrl_now - ctrl_last_time)
                                                : (ctrl_now + 65536u - ctrl_last_time));
            ctrl_last_time = ctrl_now;
            ctrl_first = false;

            ctrl_dt_us_debug = ctrl_dt_us;

            // Acquire robot state mutex
            if (osMutexAcquire(mtx_robot_stateHandle, 10) == osOK) {
#if defined(KUN2_CONTROL_TIMING)
                const uint32_t timing_motion_start = DWT->CYCCNT;
#endif
                robot.update_motion_v2(motion_now_us());
#if defined(KUN2_CONTROL_TIMING)
                timing_motion = DWT->CYCCNT - timing_motion_start;
#endif

                // ============ Dribbler: Stage A – Sensor Input ============
                robot.infra_voltage = robot.dribbler.infra_voltage_raw;
                robot.dribbler.filter_voltage();  // asymmetric LPF

                // ============ Stage B – Mode Dispatch & ZFOC State Machine ============
                // B1: determine ZFOC torque/velocity mode, run startup state machine
                const bool need_torque_mode =
                    (robot.dribbler_mode == control_config::kDribblerModeTorque) ||
                    (robot.dribbler_mode == control_config::kDribblerModeHybrid &&
                     robot.dribbler_hybrid_phase == Robot::kDribblerHybridTorquePhase);
                robot.dribbler.process_state_machine(need_torque_mode);

                // B2: CM4 mode change → queue hot switch (safe-append, never clears pending)
                if (robot.dribbler_mode != 0 && robot.dribbler_mode != last_dribbler_mode) {
                    if (robot.dribbler.current_state == DribblerZfoc::kAxisStateClosedLoopControl) {
                        if (robot.dribbler_mode == control_config::kDribblerModeTorque) {
                            robot.dribbler.queue_controller_mode_switch(true);
                        } else if (robot.dribbler_mode == control_config::kDribblerModeSpeed) {
                            robot.dribbler.queue_controller_mode_switch(false);
                        } else if (robot.dribbler_mode == control_config::kDribblerModeHybrid) {
                            robot.dribbler.queue_controller_mode_switch(true);  // enter hybrid: start torque
                        }
                    }
                }
                last_dribbler_mode = robot.dribbler_mode;

                // ============ Stage C – Hybrid (30) Anti-Bounce State Machine ============
                if (robot.dribbler_mode == control_config::kDribblerModeHybrid) {
                    // Only count on new heartbeat frames (200 Hz, every 5 ms)
                    if (robot.dribbler.heartbeat_count != last_heartbeat_count) {
                        last_heartbeat_count = robot.dribbler.heartbeat_count;
                        const bool has_ball = (robot.dribbler.infra_voltage_filt > INFRARED_THRESHOLD);

                        if (robot.dribbler_hybrid_phase == Robot::kDribblerHybridTorquePhase) {
                            // ---- Torque phase: count consecutive ball-hold frames ----
                            if (has_ball) {
                                robot.dribbler_ball_hold_count++;
                                if (robot.dribbler_ball_hold_count >= control_config::kDribblerHybridBallHoldFrames) {
                                    // Confirmed ball hold → switch to speed phase
                                    robot.dribbler_hybrid_phase = Robot::kDribblerHybridSpeedPhase;
                                    robot.dribbler_ball_hold_count = 0;  // reuse for lost-ball counting
                                    if (robot.dribbler.current_state == DribblerZfoc::kAxisStateClosedLoopControl) {
                                        robot.dribbler.queue_controller_mode_switch(false);
                                    }
                                }
                            } else {
                                // Anti-bounce: fast-decrement, never reset-to-zero on a single frame
                                if (robot.dribbler_ball_hold_count > control_config::kDribblerHybridDebounceStep) {
                                    robot.dribbler_ball_hold_count -= control_config::kDribblerHybridDebounceStep;
                                } else {
                                    robot.dribbler_ball_hold_count = 0;
                                }
                            }
                        } else {
                            // ---- Speed phase: count consecutive lost-ball frames for fallback ----
                            if (!has_ball) {
                                robot.dribbler_ball_hold_count++;
                                if (robot.dribbler_ball_hold_count >= control_config::kDribblerHybridBallLostFrames) {
                                    // Confirmed ball lost → fall back to torque phase
                                    robot.dribbler_hybrid_phase = Robot::kDribblerHybridTorquePhase;
                                    robot.dribbler_ball_hold_count = 0;
                                    if (robot.dribbler.current_state == DribblerZfoc::kAxisStateClosedLoopControl) {
                                        robot.dribbler.queue_controller_mode_switch(true);
                                    }
                                }
                            } else {
                                // Ball reappeared → reduce lost-ball suspicion
                                if (robot.dribbler_ball_hold_count > 0) {
                                    robot.dribbler_ball_hold_count--;
                                }
                            }
                        }
                    }
                }

                // ============ Stage D – Build CAN Command (Explicit 4-Branch Dispatch) ============
                const bool dribbler_enabled =
                    (robot.dribble_power != 0) &&
                    robot.motion_engine.dribbleAllowed();
                can_Message_t dribbler_cmd_msg;
                can_Message_t dribbler_stop_msg;

                if (robot.dribbler_mode == control_config::kDribblerModeTorque) {
                    // ── Branch 1: Pure Torque (10) ──
                    if (dribbler_enabled) {
                        robot.dribbler.build_torque_msg(dribbler_cmd_msg, -0.05f, 0.0f);
                        dribbler_can_cmd_id_debug = DribblerZfoc::kCanIdSetInputTorque;
                        dribbler_can_torque_debug = robot.dribble_torque_ff;
                        dribbler_can_velocity_debug = 0.0f;
                    }
                    robot.dribbler.build_torque_msg(dribbler_stop_msg, 0.0f, 0.0f);

                } else if (robot.dribbler_mode == control_config::kDribblerModeSpeed) {
                    // ── Branch 2: Pure Speed (20) ──
                    if (dribbler_enabled) {
                        const float torque_limit_abs = fabsf(robot.dribble_torque_ff);
                        robot.dribbler.build_velocity_msg(dribbler_cmd_msg, robot.dribble_velocity, torque_limit_abs);
                        dribbler_can_cmd_id_debug = DribblerZfoc::kCanIdSetInputVelocity;
                        dribbler_can_torque_debug = torque_limit_abs;
                        dribbler_can_velocity_debug = robot.dribble_velocity;
                    }
                    robot.dribbler.build_velocity_msg(dribbler_stop_msg, 0.0f, 0.0f);

                } else if (robot.dribbler_mode == control_config::kDribblerModeHybrid) {
                    // ── Branch 3: Hybrid (30) ──
                    if (robot.dribbler_hybrid_phase == Robot::kDribblerHybridTorquePhase) {
                        // Torque phase: fixed torque -0.07 Nm
                        if (dribbler_enabled) {
                            robot.dribbler.build_torque_msg(dribbler_cmd_msg,
                                control_config::kDribblerHybridTorqueNm, 0.0f);
                            dribbler_can_cmd_id_debug = DribblerZfoc::kCanIdSetInputTorque;
                            dribbler_can_torque_debug = control_config::kDribblerHybridTorqueNm;
                            dribbler_can_velocity_debug = 0.0f;
                        }
                        robot.dribbler.build_torque_msg(dribbler_stop_msg, 0.0f, 0.0f);
                    } else {
                        // Speed phase: fixed speed -100 rps, no chassis compensation
                        if (dribbler_enabled) {
                            robot.dribbler.build_velocity_msg(dribbler_cmd_msg,
                                control_config::kDribblerHybridSpeedRps,
                                control_config::kDribblerHybridTorqueLimitNm);
                            dribbler_can_cmd_id_debug = DribblerZfoc::kCanIdSetInputVelocity;
                            dribbler_can_torque_debug = control_config::kDribblerHybridTorqueLimitNm;
                            dribbler_can_velocity_debug = control_config::kDribblerHybridSpeedRps;
                        }
                        robot.dribbler.build_velocity_msg(dribbler_stop_msg, 0.0f, 0.0f);
                    }

                } else {
                    // ── Branch 4: Off or Unknown ──
                    robot.dribbler.build_torque_msg(dribbler_stop_msg, 0.0f, 0.0f);
                    robot.dribbler.build_velocity_msg(dribbler_stop_msg, 0.0f, 0.0f);
                }

                // Gate kick events by safety, sequence and original validity window.
                if (robot.dribbler.infra_voltage_filt > INFRARED_THRESHOLD) {
                    robot.infrare_flag = true;
                    if (robot.motion_engine.kickAllowed(motion_now_us())) {
                        // Report the ACTUAL pulse outcome; match execution
                        // feedback (when enabled) is rejected when the board
                        // busy policy or the timer prevents the discharge.
                        const bool executed = robot.request_kick_from_spi();
                        robot.motion_engine.noteKickExecution(motion_now_us(), executed);
                    }
                } else {
                    robot.infrare_flag = false;
                }

                can_Message_t wheel_msgs[4];
                can_Message_t extra_can_msgs[4];
                uint8_t extra_msg_count = 0;
                uint32_t current_tick = HAL_GetTick();

                for (uint8_t i = 0; i < 4; i++) {
                    const bool safe_output =
                        !robot.wheel_motors[i]->is_enabled() || !robot.motion_engine.motorsEnabled();
                    build_wheel_command(robot, i, safe_output, wheel_msgs[i]);

                    if (!robot.wheel_motors[i]->is_enabled()) {
                        if (motor_recover_state[i] == kMotorNormal) {
                            motor_recover_state[i] = kMotorDisabledWait;
                            motor_recover_tick[i] = current_tick;
                        } else if (motor_recover_state[i] == kMotorDisabledWait) {
                            if (current_tick - motor_recover_tick[i] >= control_config::kMotorRecoverDelayMs) {
                                robot.wheel_motors[i]->build_clear_error_msg(extra_can_msgs[extra_msg_count++]);
                                motor_recover_state[i] = kMotorClearErrorWait;
                                motor_recover_tick[i] = current_tick;
                            }
                        } else if (motor_recover_state[i] == kMotorClearErrorWait) {
                            if (current_tick - motor_recover_tick[i] >= control_config::kMotorClearErrorToEnableDelayMs) {
                                robot.wheel_motors[i]->build_enable_msg(extra_can_msgs[extra_msg_count++]);
                                motor_recover_state[i] = kMotorNormal;
                            }
                        }
                    } else {
                        motor_recover_state[i] = kMotorNormal;
                    }
                }

#if defined(KUN2_CONTROL_TIMING)
                const uint32_t timing_can_start = DWT->CYCCNT;
#endif
                if (osSemaphoreAcquire(sem_can_txHandle, 10) == osOK) {
                    // Send dribbler pending messages (state transitions, only when enabled)
                    if (dribbler_enabled) {
                        uint8_t keep = 0;
                        for (uint8_t i = 0; i < robot.dribbler.pending_count; i++) {
                            if (can1_bus.send_message(robot.dribbler.pending_msgs[i])) {
                                // sent OK
                            } else {
                                // failed — shift down for retry next iteration
                                if (keep < i) {
                                    robot.dribbler.pending_msgs[keep] = robot.dribbler.pending_msgs[i];
                                }
                                keep++;
                            }
                        }
                        robot.dribbler.pending_count = keep;  // only clear messages that were sent
                    }
                    // Send dribbler command only after queued mode-switch messages have been sent.
                    // This avoids one velocity-control frame with a stale zero velocity target.
                    const bool dribbler_mode_update_pending =
                        dribbler_enabled && (robot.dribbler.pending_count > 0);
                    if (robot.dribbler.current_state == DribblerZfoc::kAxisStateClosedLoopControl) {
                        if (!dribbler_mode_update_pending) {
                            can1_bus.send_message(dribbler_enabled ? dribbler_cmd_msg : dribbler_stop_msg);
                        }
                    }

                    bool sent[4] = {false, false, false, false};
                    uint8_t sent_count = 0;
                    uint8_t extra_sent_count = 0;
                    const uint32_t tx_start_tick = TIM2->CNT;

                    while (sent_count < 4 || extra_sent_count < extra_msg_count) {
                        for (uint8_t k = 0; k < 4; ++k) {
                            const uint8_t idx = (tx_rr_start + k) & 0x03;
                            if (sent[idx]) continue;
                            if (can2_bus.send_message(wheel_msgs[idx])) {
                                sent[idx] = true;
                                sent_count++;
                                tx_cmd_sent_count++;
                            }
                        }

                        while (extra_sent_count < extra_msg_count) {
                            if (can2_bus.send_message(extra_can_msgs[extra_sent_count])) {
                                extra_sent_count++;
                            } else {
                                break;
                            }
                        }

                        uint32_t wait_us = TIM2->CNT - tx_start_tick;
                        wait_us_debug = wait_us;
                        if ((sent_count == 4 && extra_sent_count == extra_msg_count) || wait_us >= kCanTxBudgetUs) {
                            break;
                        }
                    }

                    tx_cmd_drop_count += (4 - sent_count) + (extra_msg_count - extra_sent_count);
                    tx_rr_start = (tx_rr_start + 1) & 0x03;
                    osSemaphoreRelease(sem_can_txHandle);
                }
#if defined(KUN2_CONTROL_TIMING)
                timing_can = DWT->CYCCNT - timing_can_start;
#endif

                // Release mutex
                osMutexRelease(mtx_robot_stateHandle);
            }

            ctrl_end_tick = TIM2->CNT;
            // Control loop execution time can be monitored here
            exec_time_us = (ctrl_end_tick >= ctrl_start_tick) ? (ctrl_end_tick - ctrl_start_tick) : (0xFFFFFFFF - ctrl_start_tick + ctrl_end_tick);
#if defined(KUN2_CONTROL_TIMING)
            const uint32_t timing_elapsed = DWT->CYCCNT - timing_start;
            ++ctrl_timing.sequence;
            __DMB();
            record_control_timing(ctrl_timing.loop, timing_elapsed);
            record_control_timing(ctrl_timing.motion, timing_motion);
            record_control_timing(ctrl_timing.can, timing_can);
            if (timing_has_previous) {
                record_control_timing(ctrl_timing.period, timing_start - timing_previous_start);
            }
            timing_previous_start = timing_start;
            timing_has_previous = true;
            __DMB();
            ++ctrl_timing.sequence;
#endif
        }
    }
}

} // extern "C"
