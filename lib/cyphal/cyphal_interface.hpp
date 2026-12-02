/*
 *       __  ___   ________  _______  ______
 *      / / / / | / /  _/  |/  / __ \/ ____/
 *     / / / /  |/ // // /|_/ / / / / /
 *    / /_/ / /|  // //  /  / /_/ / /___
 *    \____/_/ |_/___/_/  /_/\____/\____/
 *
 *    @file cyphal_interface.hpp
 *    @brief Cyphal register, subject, and execute-command identifiers.
 *
 *    SPDX-License-Identifier: Apache-2.0
 *
 *    This file is part of UNIMOC and is licensed under Apache-2.0.
 *    See the repository LICENSE file for details.
 */
#pragma once

#include <cstdint>

/**
 * @details Canonical UNIMOC Cyphal register names and subject port IDs.
 *
 * Overview
 * ========
 * UNIMOC exposes its complete configuration and runtime interface over the
 * Cyphal (UAVCAN v1) network.  The two main mechanisms are:
 *
 *  1. **Registers** (`uavcan.register.Access` / `uavcan.register.List`)
 *     — Named key/value pairs for persistent settings.  Writing a register
 *     updates the in-RAM copy; ExecuteCommand STORE_PERSISTENT_STATES saves
 *     the changed registers to flash.
 *
 *  2. **Subjects** (publisher/subscriber port IDs)
 *     — Real-time data exchange: setpoints flow *in*, status/telemetry flow
 *     *out*.  Port IDs are themselves registers (`uavcan.pub.*`,
 *     `uavcan.sub.*`) so they can be reconfigured without firmware changes.
 *
 * Node ID and plug-and-play
 * =========================
 * If `uavcan.node.id` register equals 0 (NVM default for a fresh device)
 * the firmware participates in the Cyphal plug-and-play node-ID allocation
 * protocol (`uavcan.pnp.NodeIDAllocationData.1.0`, the Cyphal/CAN version).
 * Once an ID is allocated it is written back to `uavcan.node.id` and
 * persisted to NVM so that the same ID is used after every subsequent reset.
 *
 * Node identity
 * =============
 * `uavcan.node.description` (string, read/write) stores the human-readable
 * node name returned in `uavcan.node.GetInfo` responses.  Set it once via
 * Cyphal to give the drive a meaningful identity in the network (e.g.,
 * "unimoc.propulsion.left").  The value is stored in NvmSettings::identity.
 * The hardware unique-ID used for GetInfo/PnP is sourced directly from the
 * hardware layer at runtime (not from NvmSettings).
 *
 * Setpoints and control mode
 * ==========================
 * Runtime setpoints are **not** persisted to NVM — they are ephemeral and
 * sourced from Cyphal subjects each cycle.  For UDRAL servo-style interfaces
 * (`reg.udral.service.actuator.servo/_.0.1`) the active control mode is
 * selected from the first finite kinematics field of the setpoint
 * (`position -> POSITION`, `velocity -> SPEED`, else `torque -> TORQUE`).
 * The *initial* control mode after boot is still stored in
 * NvmSettings::control_mode and can be changed by writing
 * the `unimoc.control.mode` register.
 *
 * All settings available via Cyphal
 * ==================================
 * Every field of NvmSettings has a corresponding register entry listed in the
 * `reg` namespace below (the table is `ForEachRegister()` in
 * settings_registers.hpp).  Writing any of those registers over Cyphal
 * updates the parameter in RAM; a store command persists it.  The complete
 * drive configuration (motor parameters, controller gains, limits, identity,
 * ports) is accessible without physical access to the hardware. The
 * `unimoc.startup.results` register of the startup FSM is served by the drive
 * (src/drive/commissioning.hpp); it is not persistent. The FSM itself runs on
 * the commissioning commands and status message.
 */

namespace unimoc::cyphal {

// ============================================================================
// Standard Cyphal node registers
// ============================================================================

/// @defgroup std_registers Standard Cyphal registers
/// @{

namespace reg {
// --- Node identity and topology ---

/// Cyphal node ID [1..127].  0 triggers PnP allocation at boot.
/// Type: natural16[1] (read/write, persistent)
inline constexpr const char* kNodeId = "uavcan.node.id";

/// Human-readable UTF-8 node description / name (max 50 bytes).
/// Maps to node_identity::name and returned in GetInfo.
/// Type: string (read/write, persistent)
inline constexpr const char* kNodeDescription = "uavcan.node.description";

// --- System parameters ---

/// Active motor type: 0=PMSM, 1=ASM, 2=EESM.
/// Type: natural8[1] (read/write, persistent)
inline constexpr const char* kMotorType = "unimoc.motor.type";

/// Motor pole-pair count.
/// Type: natural8[1] (read/write, persistent)
inline constexpr const char* kMotorPolePairs = "unimoc.motor.pole_pairs";

/// Active control mode on boot: 0=TORQUE, 1=SPEED, 2=POSITION.
/// Type: natural8[1] (read/write, persistent)
inline constexpr const char* kControlMode = "unimoc.control.mode";

// --- Stator winding parameters ---

/// Stator phase resistance [Ω].
/// Type: real32[1] (read/write, persistent)
inline constexpr const char* kStatorR = "unimoc.motor.stator.R";

/// Stator inductance [H].
/// Type: real32[1] (read/write, persistent)
inline constexpr const char* kStatorL = "unimoc.motor.stator.L";

/// Winding temperature at which unimoc.motor.stator.R was measured [°C].
/// Type: real32[1] (read/write, persistent)
inline constexpr const char* kStatorRTemperature = "unimoc.motor.stator.R_temperature";

// --- Thermal model of the motor (docs/motor_thermal_plan.md) ---
// Type of each: real32[1] (read/write, persistent)

/// Ambient temperature, start value of the estimate [°C].
inline constexpr const char* kThermalAmbient = "unimoc.motor.thermal.ambient";
/// Heat capacity of the winding [J/K].
inline constexpr const char* kThermalCWinding = "unimoc.motor.thermal.C_winding";
/// Heat capacity of the stator and the housing [J/K].
inline constexpr const char* kThermalCStator = "unimoc.motor.thermal.C_stator";
/// Thermal resistance from the winding to the stator [K/W].
inline constexpr const char* kThermalRWinding = "unimoc.motor.thermal.R_winding";
/// Thermal resistance from the stator to the ambient [K/W].
inline constexpr const char* kThermalRStator = "unimoc.motor.thermal.R_stator";
/// Winding temperature where the current derating starts [°C].
inline constexpr const char* kThermalDerateStart = "unimoc.motor.thermal.derate_start";
/// Winding temperature at zero current [°C].
inline constexpr const char* kThermalLimit = "unimoc.motor.thermal.limit";
/// Largest electrical speed of a stator resistance window [rad/s].
inline constexpr const char* kThermalRsSpeedMax = "unimoc.motor.thermal.rs_speed_max";
/// Smallest current of a stator resistance window [A].
inline constexpr const char* kThermalRsCurrentMin = "unimoc.motor.thermal.rs_current_min";
/// Time constant of the correction from the stator resistance [s]; 0 off.
inline constexpr const char* kThermalRsCorrectionTime = "unimoc.motor.thermal.rs_correction_time";
/// Estimated winding temperature [degC]. Type: real32[1] (read-only, volatile)
inline constexpr const char* kMotorTemperatureWinding = "unimoc.motor.temperature.winding";
/// Estimated stator temperature [degC]. Type: real32[1] (read-only, volatile)
inline constexpr const char* kMotorTemperatureStator = "unimoc.motor.temperature.stator";
/// Winding temperature of the last stator resistance estimate [degC]; NaN: none.
/// Type: real32[1] (read-only, volatile)
inline constexpr const char* kMotorTemperatureRs = "unimoc.motor.temperature.rs";
/// 1: the last stator resistance estimate lay outside the plausibility gates and was not used.
/// Type: bit[1] (read-only, volatile)
inline constexpr const char* kMotorTemperatureRsRejected = "unimoc.motor.temperature.rs_rejected";
/// RMS of |i_dq| over the last window of the thermal model [A]. Type: real32[1] (read-only, volatile)
inline constexpr const char* kMotorTemperatureCurrent = "unimoc.motor.temperature.current";
/// Time constant of the correction from a motor temperature sensor [s]; 0: only reported.
inline constexpr const char* kThermalSensorCorrectionTime = "unimoc.motor.thermal.sensor_correction_time";

// --- PMSM / EESM parameters ---

/// Permanent-magnet flux linkage ψ_PM [Wb].
/// Type: real32[1] (read/write, persistent)
inline constexpr const char* kPmsmFluxPm = "unimoc.motor.pmsm.flux_pm";

/// d-axis inductance L_d [H].
/// Type: real32[1] (read/write, persistent)
inline constexpr const char* kPmsmLD = "unimoc.motor.pmsm.L_d";

/// q-axis inductance L_q [H].
/// Type: real32[1] (read/write, persistent)
inline constexpr const char* kPmsmLQ = "unimoc.motor.pmsm.L_q";

// --- ASM parameters ---

/// ASM rotor resistance [Ω].
/// Type: real32[1] (read/write, persistent)
inline constexpr const char* kAsmRR = "unimoc.motor.asm.R_r";

/// ASM stator resistance [Ω].
/// Type: real32[1] (read/write, persistent)
inline constexpr const char* kAsmRS = "unimoc.motor.asm.R_s";

/// ASM stator self-inductance [H].
/// Type: real32[1] (read/write, persistent)
inline constexpr const char* kAsmLS = "unimoc.motor.asm.L_s";

/// ASM rotor self-inductance [H].
/// Type: real32[1] (read/write, persistent)
inline constexpr const char* kAsmLR = "unimoc.motor.asm.L_r";

/// ASM mutual (magnetising) inductance [H].
/// Type: real32[1] (read/write, persistent)
inline constexpr const char* kAsmLM = "unimoc.motor.asm.L_m";

// --- Mechanical observer (Kalman filter) ---

/// Rotor + load inertia J [kg·m²].
/// Type: real32[1] (read/write, persistent)
inline constexpr const char* kMotorJ = "unimoc.motor.mechanics.J";

/// Kalman filter process noise variance Q.
/// Type: real32[1] (read/write, persistent)
inline constexpr const char* kMechObsQ = "unimoc.observer.mech.Q";

/// Kalman filter measurement noise variance R.
/// Type: real32[1] (read/write, persistent)
inline constexpr const char* kMechObsR = "unimoc.observer.mech.R";

// --- PMSM flux observer ---

/// PMSM flux observer d-axis anti-drift feedback gain C_d [1/s].
/// Type: real32[1] (read/write, persistent)
inline constexpr const char* kPmsmFluxObsCD = "unimoc.observer.pmsm_flux.C_d";

/// PMSM flux observer q-axis anti-drift feedback gain C_q [1/s].
/// Type: real32[1] (read/write, persistent)
inline constexpr const char* kPmsmFluxObsCQ = "unimoc.observer.pmsm_flux.C_q";

/// Speed weighting k of the flux angle measurement, R_flux = R + k / omega^2 [rad^2 (rad/s)^2].
/// Type: real32[1] (read/write, persistent)
inline constexpr const char* kPmsmFluxObsRSpeed = "unimoc.observer.pmsm_flux.R_speed";

// --- Hall sensors ---

/// 1 fuses the Hall sensors into the observer, 0 ignores them.
/// Type: natural8[1] (read/write, persistent)
inline constexpr const char* kHallEnable = "unimoc.observer.hall.enable";

/// Electrical angle at which Hall A rises [rad].
/// Type: real32[1] (read/write, persistent)
inline constexpr const char* kHallOffset = "unimoc.observer.hall.offset";

/// Order of the Hall inputs (observer::MapHallCode()): 0 A B C as wired, 1 A C B,
/// 2 B A C, 3 B C A, 4 C A B, 5 C B A. M5 measures it with the offset.
/// Type: natural8[1] (read/write, persistent)
inline constexpr const char* kHallMap = "unimoc.observer.hall.map";

/// Measurement noise of a Hall edge [rad^2].
/// Type: real32[1] (read/write, persistent)
inline constexpr const char* kHallREdge = "unimoc.observer.hall.R_edge";

/// Measurement noise of the Hall sector bound [rad^2].
/// Type: real32[1] (read/write, persistent)
inline constexpr const char* kHallRSector = "unimoc.observer.hall.R_sector";

// --- ASM flux observer gains ---

/// ASM stator-current correction gain g_i [1/s].
/// Type: real32[1] (read/write, persistent)
inline constexpr const char* kAsmObsGI = "unimoc.observer.asm_flux.g_i";

/// ASM rotor-flux correction gain g_flux [Wb/(A·s)].
/// Type: real32[1] (read/write, persistent)
inline constexpr const char* kAsmObsGFlux = "unimoc.observer.asm_flux.g_flux";

// --- ASM flux controller ---

/// ASM flux controller proportional gain [A/Wb].
/// Type: real32[1] (read/write, persistent)
inline constexpr const char* kAsmFluxKp = "unimoc.control.asm_flux.kp";

/// ASM flux controller integral gain [A/(Wb·s)].
/// Type: real32[1] (read/write, persistent)
inline constexpr const char* kAsmFluxKi = "unimoc.control.asm_flux.ki";

/// ASM flux controller minimum d-axis current [A].
/// Type: real32[1] (read/write, persistent)
inline constexpr const char* kAsmFluxIDMin = "unimoc.control.asm_flux.i_d_min";

/// ASM flux controller maximum d-axis current [A].
/// Type: real32[1] (read/write, persistent)
inline constexpr const char* kAsmFluxIDMax = "unimoc.control.asm_flux.i_d_max";
/// Rotor flux reference |psi_r*| of the ASM flux controller [Wb]. Type: real32[1] (read/write, persistent)
inline constexpr const char* kAsmFluxPsiR = "unimoc.control.asm_flux.psi_r";

// --- Field weakening ---

/// Maximum voltage vector magnitude (normalised).
/// Type: real32[1] (read/write, persistent)
inline constexpr const char* kFwVMax = "unimoc.control.fw.v_max";

/// Field-weakening integrator gain [A/(V·s)].
/// Type: real32[1] (read/write, persistent)
inline constexpr const char* kFwKi = "unimoc.control.fw.ki";

/// Most negative i_d allowed [A].
/// Type: real32[1] (read/write, persistent)
inline constexpr const char* kFwIDMin = "unimoc.control.fw.i_d_min";

// --- SVM modulator ---

/// Minimum PWM duty cycle.
/// Type: real32[1] (read/write, persistent)
inline constexpr const char* kSvmDutyMin = "unimoc.control.svm.duty_min";

/// Maximum PWM duty cycle.
/// Type: real32[1] (read/write, persistent)
inline constexpr const char* kSvmDutyMax = "unimoc.control.svm.duty_max";

// --- Dead-time compensation ---

/// Gate-driver dead time [s].
/// Type: real32[1] (read/write, persistent)
inline constexpr const char* kDtcDeadTime = "unimoc.control.dtc.dead_time";

/// Phase-current zero-crossing threshold [A].
/// Type: real32[1] (read/write, persistent)
inline constexpr const char* kDtcIThreshold = "unimoc.control.dtc.i_threshold";

// --- EESM excitation controller ---

/// Excitation mode: 0=CurrentMode, 1=FluxMode.
/// Type: natural8[1] (read/write, persistent)
inline constexpr const char* kExcitMode = "unimoc.control.excitation.mode";

/// Excitation controller L_m [H].
/// Type: real32[1] (read/write, persistent)
inline constexpr const char* kExcitLM = "unimoc.control.excitation.L_m";

/// Excitation controller proportional gain [V/A].
/// Type: real32[1] (read/write, persistent)
inline constexpr const char* kExcitKp = "unimoc.control.excitation.kp";

/// Excitation controller integral gain [V/(A·s)].
/// Type: real32[1] (read/write, persistent)
inline constexpr const char* kExcitKi = "unimoc.control.excitation.ki";

/// Minimum rotor excitation current [A].
/// Type: real32[1] (read/write, persistent)
inline constexpr const char* kExcitIFMin = "unimoc.control.excitation.i_f_min";

/// Maximum rotor excitation current [A].
/// Type: real32[1] (read/write, persistent)
inline constexpr const char* kExcitIFMax = "unimoc.control.excitation.i_f_max";

// --- EESM excitation observer ---

/// Excitation observer LPF time constant [s].
/// Type: real32[1] (read/write, persistent)
inline constexpr const char* kExcitObsTau = "unimoc.observer.excitation.tau";

/// Excitation observer L_m [H].
/// Type: real32[1] (read/write, persistent)
inline constexpr const char* kExcitObsLM = "unimoc.observer.excitation.L_m";

// --- Speed controller ---

/// Speed loop proportional gain [N m per rad/s of mechanical speed].
/// Type: real32[1] (read/write, persistent)
inline constexpr const char* kSpeedKp = "unimoc.control.speed.kp";

/// Speed loop integral gain 1/T_i [1/s].
/// Type: real32[1] (read/write, persistent)
inline constexpr const char* kSpeedKi = "unimoc.control.speed.ki";

/// Largest rate of change of the speed reference [rad/s^2]; 0: no ramp.
/// Type: real32[1] (read/write, persistent)
inline constexpr const char* kSpeedAccelLimit = "unimoc.control.speed.accel_limit";

// --- Position controller ---

/// Position loop proportional gain [rad/s per rad].
/// Type: real32[1] (read/write, persistent)
inline constexpr const char* kPosKp = "unimoc.control.pos.kp";

/// Speed loop proportional gain.
/// Type: real32[1] (read/write, persistent)
inline constexpr const char* kPosKpSpeed = "unimoc.control.pos.kp_speed";

/// Speed loop integral gain.
/// Type: real32[1] (read/write, persistent)
inline constexpr const char* kPosKiSpeed = "unimoc.control.pos.ki_speed";

/// Maximum mechanical angular velocity [rad/s].
/// Type: real32[1] (read/write, persistent)
inline constexpr const char* kPosSpeedLimit = "unimoc.control.pos.speed_limit";

/// Maximum speed-demand acceleration [rad/s²].
/// Type: real32[1] (read/write, persistent)
inline constexpr const char* kPosAccelLimit = "unimoc.control.pos.accel_limit";

/// Torque bound of a move the drive plans itself (a position setpoint
/// without a trajectory) [N m]; 0: only the motor and battery limits.
/// Type: real32[1] (read/write, persistent)
inline constexpr const char* kPosTorqueLimit = "unimoc.control.pos.torque_limit";

/// In-position position tolerance [rad].
/// Type: real32[1] (read/write, persistent)
inline constexpr const char* kPosPosTol = "unimoc.control.pos.position_tolerance";

/// In-position speed tolerance [rad/s].
/// Type: real32[1] (read/write, persistent)
inline constexpr const char* kPosSpeedTol = "unimoc.control.pos.speed_tolerance";

/// Constant homing search velocity [rad/s].
/// Type: real32[1] (read/write, persistent)
inline constexpr const char* kPosHomingSpeed = "unimoc.control.pos.homing_speed";

/// Current bound of the homing run [A]; reached at the stop, it ends the
/// search. 0: homing off (START_HOMING refused).
/// Type: real32[1] (read/write, persistent)
inline constexpr const char* kPosHomingCurrent = "unimoc.control.pos.homing_current";

// --- Motor operating limits ---

/// Maximum motor (resultant stator vector) current [A].
/// Type: real32[1] (read/write, persistent)
inline constexpr const char* kMotorIMax = "unimoc.motor.limits.i_max";

/// Maximum electrical angular velocity (forward) [rad/s].
/// Type: real32[1] (read/write, persistent)
inline constexpr const char* kMotorOmegaMax = "unimoc.motor.limits.omega_max";

/// Maximum electrical angular velocity (reverse, negative) [rad/s].
/// Type: real32[1] (read/write, persistent)
inline constexpr const char* kMotorOmegaMin = "unimoc.motor.limits.omega_min";

/// Maximum battery discharge (drive) current [A].
/// Type: real32[1] (read/write, persistent)
inline constexpr const char* kBatteryDriveIMax = "unimoc.battery.limits.drive_current";

/// Maximum battery charge (regen) current [A].
/// Type: real32[1] (read/write, persistent)
inline constexpr const char* kBatteryChargeIMax = "unimoc.battery.limits.charge_current";

/// DC-link voltage above which regenerative braking is derated [V].
/// Type: real32[1] (read/write, persistent)
inline constexpr const char* kBatteryRegenDerateVoltage = "unimoc.battery.limits.regen_derate_voltage";

/// DC-link voltage at which the drive trips the power stage [V].
/// Type: real32[1] (read/write, persistent)
inline constexpr const char* kBatteryTripVoltage = "unimoc.battery.limits.trip_voltage";

/// DC-link voltage below which the drive current is derated [V].
/// Type: real32[1] (read/write, persistent)
inline constexpr const char* kBatteryDriveDerateVoltage = "unimoc.battery.limits.drive_derate_voltage";

/// DC-link voltage at which no drive current is allowed [V].
/// Type: real32[1] (read/write, persistent)
inline constexpr const char* kBatteryCutoffVoltage = "unimoc.battery.limits.cutoff_voltage";

// --- PWM frequency ---

/// PWM switching frequency: 16/20/24/28/32/40/48/64 kHz, 0 selects it from the inductance [Hz].
/// Type: real32[1] (read/write, persistent)
inline constexpr const char* kPwmFrequency = "unimoc.control.pwm_frequency";

/// PWM half periods per control step: 1, 2, 4 or 8, 0 the fastest the board runs.
/// Type: natural8[1] (read/write, persistent)
inline constexpr const char* kControlDivider = "unimoc.control.divider";

// --- d/q-axis current controller ---

/// d-axis proportional gain [V/A].
/// Type: real32[1] (read/write, persistent)
inline constexpr const char* kCurrentKpD = "unimoc.control.current.kp_d";

/// d-axis integral gain [V/(A·s)].
/// Type: real32[1] (read/write, persistent)
inline constexpr const char* kCurrentKiD = "unimoc.control.current.ki_d";

/// q-axis proportional gain [V/A].
/// Type: real32[1] (read/write, persistent)
inline constexpr const char* kCurrentKpQ = "unimoc.control.current.kp_q";

/// q-axis integral gain [V/(A·s)].
/// Type: real32[1] (read/write, persistent)
inline constexpr const char* kCurrentKiQ = "unimoc.control.current.ki_q";

/// Maximum voltage vector magnitude (normalised by V_dc).
/// Type: real32[1] (read/write, persistent)
inline constexpr const char* kCurrentVMax = "unimoc.control.current.v_max";

// =========================================================================
// Hardware startup aid
// =========================================================================

// The actions of the startup aid are commissioning commands
// (unimoc.drive.CommissioningStatus.0.1 COMMAND_*), its state the status
// message on kPubCommissioning; the results stay registers.

/// Read-back of pass/fail status flags, one byte per FSM step (1=pass, 0=fail/pending).
/// Type: uint8[<=14] (read-only)
inline constexpr const char* kStartupResults = "unimoc.startup.results";
/// Results of the motor identification (real32, base units, read only; NaN: not measured).
inline constexpr const char* kIdentifyResultR = "unimoc.identify.result.R";
inline constexpr const char* kIdentifyResultDeadTime = "unimoc.identify.result.dead_time";
inline constexpr const char* kIdentifyResultDeadTimeVoltage = "unimoc.identify.result.dead_time_voltage";
inline constexpr const char* kIdentifyResultLd = "unimoc.identify.result.L_d";
inline constexpr const char* kIdentifyResultLq = "unimoc.identify.result.L_q";
inline constexpr const char* kIdentifyResultL = "unimoc.identify.result.L";
inline constexpr const char* kIdentifyResultRAc = "unimoc.identify.result.R_ac";
inline constexpr const char* kIdentifyResultFluxPm = "unimoc.identify.result.flux_pm";
inline constexpr const char* kIdentifyResultFluxPmSpread = "unimoc.identify.result.flux_pm_spread";
inline constexpr const char* kIdentifyResultHallOffset = "unimoc.identify.result.hall_offset";
inline constexpr const char* kIdentifyResultHallDeviation = "unimoc.identify.result.hall_deviation";
inline constexpr const char* kIdentifyResultHallLag = "unimoc.identify.result.hall_lag";
inline constexpr const char* kIdentifyResultHallMap = "unimoc.identify.result.hall_map";
inline constexpr const char* kIdentifyResultTurnPolePairs = "unimoc.identify.result.turn_pole_pairs";

/// Computed phase-A current-sense gain correction factor [dimensionless].
/// Type: real32[1] (read-only after CURRENT_SENSE_CALIBRATION step)
inline constexpr const char* kStartupGainA = "unimoc.startup.gain_a";

/// Computed phase-B current-sense gain correction factor [dimensionless].
/// Type: real32[1] (read-only after CURRENT_SENSE_CALIBRATION step)
inline constexpr const char* kStartupGainB = "unimoc.startup.gain_b";

/// Computed phase-C current-sense gain correction factor [dimensionless].
/// Type: real32[1] (read-only after CURRENT_SENSE_CALIBRATION step)
inline constexpr const char* kStartupGainC = "unimoc.startup.gain_c";

/// Computed DC-link voltage ADC gain correction factor [dimensionless].
/// Type: real32[1] (read-only after DC_LINK_VOLTAGE_CHECK step)
inline constexpr const char* kStartupGainVdc = "unimoc.startup.gain_vdc";

/// Measured phase-A current-sense zero offset [A].
/// Type: real32[1] (read-only after ADC_OFFSET_CAL step)
inline constexpr const char* kStartupAdcOffsetA = "unimoc.startup.adc_offset_a";

/// Measured phase-B current-sense zero offset [A].
/// Type: real32[1] (read-only after ADC_OFFSET_CAL step)
inline constexpr const char* kStartupAdcOffsetB = "unimoc.startup.adc_offset_b";

/// Measured phase-C current-sense zero offset [A].
/// Type: real32[1] (read-only after ADC_OFFSET_CAL step)
inline constexpr const char* kStartupAdcOffsetC = "unimoc.startup.adc_offset_c";

// =========================================================================
// Execution times of the interrupts (M0, CONFIG_UNIMOC_HOT_PATH_TIMING)
// =========================================================================

/// Whole sample interrupt (every sample), including its control step:
/// min, mean, max [timestamp-clock cycles] and the number of records.
/// Type: natural32[4] (read-only)
inline constexpr const char* kTimingSampleIsr = "unimoc.timing.sample_isr";

/// The control step of one sample alone (the name predates the per-sample
/// control): min, mean, max [cycles], records.
/// Type: natural32[4] (read-only)
inline constexpr const char* kTimingControlCycle = "unimoc.timing.control_cycle";

/// The observer alone: min, mean, max [cycles], records.
/// Type: natural32[4] (read-only)
inline constexpr const char* kTimingObserver = "unimoc.timing.observer";

/// Duties written after the peak they were meant for and control cycles that
/// ended while the observer still ran, since start.
/// Type: natural32[2] (read-only)
inline constexpr const char* kTimingOverruns = "unimoc.timing.overruns";

/// Frequency of the timestamp clock the times count in [Hz].
/// Type: natural32[1] (read-only)
inline constexpr const char* kTimingClockHz = "unimoc.timing.clock_hz";

/// Timing the current control runs: PWM frequency, control-step rate,
/// observer rate [Hz], the control divider in half periods and the highest duty the current sensing
/// allows (settings::ResolveControlTiming()).
/// Type: real32[5] (read-only)
inline constexpr const char* kTimingPwm = "unimoc.timing.pwm";

/// PWM frequency for the inductance of the running settings [Hz], the
/// current ripple there and at the running PWM frequency [A peak to peak]
/// (settings::SuggestedPwmFrequency()).
/// Type: real32[3] (read-only)
inline constexpr const char* kTimingPwmSuggestion = "unimoc.timing.pwm_suggestion";

// New statistics: ExecuteCommand cmd::kCmdResetTiming (the overrun counters keep counting).

// --- Cyphal ports of the drive (standard port-ID registers) ---
//
// Port-ID registers follow the Cyphal convention `uavcan.<pub|sub>.<name>.id`
// (natural16[1], 65535 = disabled) with a read-only `.type` companion that
// names the data type. A changed port-ID takes effect after a restart.

/// Readiness (arming) of the drive: SLEEP/STANDBY disable, ENGAGED enables.
/// Data type: reg.udral.service.common.Readiness.0.1
/// Type: natural16[1] (read/write, persistent)
inline constexpr const char* kSubReadinessId = "uavcan.sub.readiness.id";
/// Type name of the readiness subscription. Type: string (read-only)
inline constexpr const char* kSubReadinessType = "uavcan.sub.readiness.type";

/// d/q current setpoint of the drive.
/// Data type: unimoc.drive.CurrentSetpoint.0.1
/// Type: natural16[1] (read/write, persistent)
inline constexpr const char* kSubCurrentSetpointId = "uavcan.sub.current_setpoint.id";
/// Type name of the current setpoint subscription. Type: string (read-only)
inline constexpr const char* kSubCurrentSetpointType = "uavcan.sub.current_setpoint.type";

/// Torque setpoint, converted to i_q with the PMSM torque constant.
/// Data type: uavcan.si.unit.torque.Scalar.1.0
/// Type: natural16[1] (read/write, persistent)
inline constexpr const char* kSubTorqueSetpointId = "uavcan.sub.torque_setpoint.id";
/// Type name of the torque setpoint subscription. Type: string (read-only)
inline constexpr const char* kSubTorqueSetpointType = "uavcan.sub.torque_setpoint.type";

/// Mechanical speed setpoint (speed mode).
/// Data type: uavcan.si.unit.angular_velocity.Scalar.1.0
/// Type: natural16[1] (read/write, persistent)
inline constexpr const char* kSubSpeedSetpointId = "uavcan.sub.speed_setpoint.id";
/// Type name of the speed setpoint subscription. Type: string (read-only)
inline constexpr const char* kSubSpeedSetpointType = "uavcan.sub.speed_setpoint.type";

/// Mechanical position setpoint relative to home (position mode).
/// Data type: uavcan.si.unit.angle.Scalar.1.0
/// Type: natural16[1] (read/write, persistent)
inline constexpr const char* kSubPositionSetpointId = "uavcan.sub.position_setpoint.id";
/// Type name of the position setpoint subscription. Type: string (read-only)
inline constexpr const char* kSubPositionSetpointType = "uavcan.sub.position_setpoint.type";

/// UDRAL servo setpoint; the first finite kinematic field selects the mode.
/// Data type: reg.udral.physics.dynamics.rotation.Planar.0.1
/// Type: natural16[1] (read/write, persistent)
inline constexpr const char* kSubServoSetpointId = "uavcan.sub.servo_setpoint.id";
/// Type name of the servo setpoint subscription. Type: string (read-only)
inline constexpr const char* kSubServoSetpointType = "uavcan.sub.servo_setpoint.type";

/// Current-controller trace of the drive.
/// Data type: unimoc.drive.Telemetry.0.1
/// Type: natural16[1] (read/write, persistent)
inline constexpr const char* kPubTelemetryId = "uavcan.pub.telemetry.id";
/// Type name of the telemetry publication. Type: string (read-only)
inline constexpr const char* kPubTelemetryType = "uavcan.pub.telemetry.type";

/// Publication rate of the telemetry [Hz]; 0 stops it.
/// Type: real32[1] (read/write, persistent)
inline constexpr const char* kTelemetryRate = "unimoc.telemetry.rate";

/// Time without a new readiness or setpoint message after which the drive
/// disengages (readiness) or falls back to zero current (setpoints) [s].
/// Type: real32[1] (read/write, persistent)
inline constexpr const char* kCommandTimeout = "unimoc.control.command_timeout";

// ---- Cart (docs/system_plan.md, sections 6.2 and 7) ----

/// Wheel command of the vehicle dynamics controller (VDC).
/// Data type: unimoc.cart.WheelCommand.0.1
/// Type: natural16[1] (read/write, persistent)
inline constexpr const char* kSubWheelCommandId = "uavcan.sub.wheel_command.id";
/// Type name of the wheel command subscription. Type: string (read-only)
inline constexpr const char* kSubWheelCommandType = "uavcan.sub.wheel_command.type";

/// Pedals of the pedal unit, used in limp-home mode.
/// Data type: unimoc.cart.PedalState.0.1
/// Type: natural16[1] (read/write, persistent)
inline constexpr const char* kSubPedalStateId = "uavcan.sub.pedal_state.id";
/// Type name of the pedal state subscription. Type: string (read-only)
inline constexpr const char* kSubPedalStateType = "uavcan.sub.pedal_state.type";

/// Battery state and current limits of the BMS.
/// Data type: unimoc.cart.BatteryStatus.0.1
/// Type: natural16[1] (read/write, persistent)
inline constexpr const char* kSubBatteryStatusId = "uavcan.sub.battery_status.id";
/// Type name of the battery status subscription. Type: string (read-only)
inline constexpr const char* kSubBatteryStatusType = "uavcan.sub.battery_status.type";

/// State of the drive for the VDC.
/// Data type: unimoc.cart.DriveStatus.0.3
/// Type: natural16[1] (read/write, persistent)
inline constexpr const char* kPubDriveStatusId = "uavcan.pub.drive_status.id";
/// Type name of the drive status publication. Type: string (read-only)
inline constexpr const char* kPubDriveStatusType = "uavcan.pub.drive_status.type";

/// Commissioning status publication (startup aid, motor identification).
/// Data type: unimoc.drive.CommissioningStatus.0.1
/// Type: natural16[1] (read/write, persistent)
inline constexpr const char* kPubCommissioningId = "uavcan.pub.commissioning.id";
/// Type name of the commissioning status publication. Type: string (read-only)
inline constexpr const char* kPubCommissioningType = "uavcan.pub.commissioning.type";

/// EESM: field current command of the drive to its excitation module.
/// Data type: unimoc.excitation.Command.0.1
/// Type: natural16[1] (read/write, persistent)
inline constexpr const char* kPubExcitationCommandId = "uavcan.pub.excitation_command.id";
/// Type name of the excitation command publication. Type: string (read-only)
inline constexpr const char* kPubExcitationCommandType = "uavcan.pub.excitation_command.type";

/// EESM: state of the excitation module (measured field current).
/// Data type: unimoc.excitation.Status.0.1
/// Type: natural16[1] (read/write, persistent)
inline constexpr const char* kSubExcitationStatusId = "uavcan.sub.excitation_status.id";
/// Type name of the excitation status subscription. Type: string (read-only)
inline constexpr const char* kSubExcitationStatusType = "uavcan.sub.excitation_status.type";

/// EESM: field current setpoint of the bus; overrides the drive's own field current while fresh.
/// Data type: uavcan.si.unit.electric_current.Scalar.1.0
/// Type: natural16[1] (read/write, persistent)
inline constexpr const char* kSubExcitationSetpointId = "uavcan.sub.excitation_setpoint.id";
/// Type name of the excitation setpoint subscription. Type: string (read-only)
inline constexpr const char* kSubExcitationSetpointType = "uavcan.sub.excitation_setpoint.type";

/// Homing state publication (0 IDLE, 1 SEARCHING, 2 ZEROING, 3 DONE, 4 FAULT).
/// Data type: uavcan.primitive.scalar.Natural8.1.0
/// Type: natural16[1] (read/write, persistent)
inline constexpr const char* kPubHomingStateId = "uavcan.pub.homing_state.id";
/// Type name of the homing state publication. Type: string (read-only)
inline constexpr const char* kPubHomingStateType = "uavcan.pub.homing_state.type";

/// Wheel of this drive: 0 front left, 1 front right, 2 rear left, 3 rear right.
/// Type: natural8[1] (read/write, persistent)
inline constexpr const char* kCartWheel = "unimoc.cart.wheel";

/// 1: positive rotor torque drives the cart backward (wheel mounted mirrored).
/// Type: natural8[1] (read/write, persistent)
inline constexpr const char* kCartReversed = "unimoc.cart.reversed";

/// Time without a wheel command, pedal state or battery status after which
/// the drive stops using it [s]; at most unimoc.control.command_timeout.
/// Type: real32[1] (read/write, persistent)
inline constexpr const char* kCartTimeout = "unimoc.cart.timeout";

/// Publication rate of the drive status [Hz]; 0 stops it.
/// Type: real32[1] (read/write, persistent)
inline constexpr const char* kCartStatusRate = "unimoc.cart.status_rate";

/// Rate at which the cart torque changes when the source changes (limp-home,
/// stop) [N m/s].
/// Type: real32[1] (read/write, persistent)
inline constexpr const char* kCartTorqueRamp = "unimoc.cart.torque_ramp";

/// Wheel torque of a fully pressed pedal in limp-home mode [N m].
/// Type: real32[1] (read/write, persistent)
inline constexpr const char* kCartLimpHomeTorque = "unimoc.cart.limp_home_torque";

/// Wheel torque with which the drive brakes the cart to standstill when the
/// VDC and the pedal unit are lost or the bus went off [N m]; the DC-link and
/// battery limits cut it. 0 lets the cart coast.
/// Type: real32[1] (read/write, persistent)
inline constexpr const char* kCartStopTorque = "unimoc.cart.stop_torque";

/// Wheel speed below which the cart counts as standing still [rad/s]: the
/// limp-home brake fades out below it, and the drive returns from limp-home
/// to the VDC only below it.
/// Type: real32[1] (read/write, persistent)
inline constexpr const char* kCartStandstillSpeed = "unimoc.cart.standstill_speed";

/// Share of the BMS current limits this drive may use (0 to 1); the drives
/// of one battery share its limits.
/// Type: real32[1] (read/write, persistent)
inline constexpr const char* kCartBatteryShare = "unimoc.cart.battery_share";

// ---- Accelerator and brake lever (docs/jacobi_plan.md, section 3) ----

/// 0 off, 1 accelerator, 2 accelerator and brake lever: the local torque setpoint of the drive.
/// Type: natural8[1] (read/write, persistent)
inline constexpr const char* kAccelMode = "unimoc.accel.mode";
/// Accelerator sensor voltage when released [V]. Type: real32[1] (read/write, persistent)
inline constexpr const char* kAccelThrottleMin = "unimoc.accel.throttle_min";
/// Accelerator sensor voltage when fully pressed [V]. Type: real32[1] (read/write, persistent)
inline constexpr const char* kAccelThrottleMax = "unimoc.accel.throttle_max";
/// Brake lever sensor voltage when released [V]. Type: real32[1] (read/write, persistent)
inline constexpr const char* kAccelBrakeMin = "unimoc.accel.brake_min";
/// Brake lever sensor voltage when fully pulled [V]. Type: real32[1] (read/write, persistent)
inline constexpr const char* kAccelBrakeMax = "unimoc.accel.brake_max";
/// Drive torque at the fully pressed accelerator [N m]. Type: real32[1] (read/write, persistent)
inline constexpr const char* kAccelTorqueMax = "unimoc.accel.torque_max";
/// Regenerative braking torque at the fully pulled brake lever [N m]. Type: real32[1] (read/write,
/// persistent)
inline constexpr const char* kAccelBrakeTorqueMax = "unimoc.accel.brake_torque_max";
/// The drive stays engaged this long after both inputs were released [s]. Type: real32[1] (read/write,
/// persistent)
inline constexpr const char* kAccelEngageHold = "unimoc.accel.engage_hold";

// ---- Board inputs (read-only, board_inputs_interface.hpp) ----

/// The power board is plugged in (Jacobi: PWR_DET); without the detect input always 1.
/// Type: bit[1] (read-only)
inline constexpr const char* kBoardPowerBoard = "unimoc.board.power_board";
/// Gate driver supply +12P [V]; NaN without the input. Type: real32[1] (read-only)
inline constexpr const char* kBoardGateSupply = "unimoc.board.gate_supply";
/// Accelerator sensor voltage [V]; NaN without the input. Type: real32[1] (read-only)
inline constexpr const char* kBoardAccelerator = "unimoc.board.accelerator";
/// Brake lever sensor voltage [V]; NaN without the input. Type: real32[1] (read-only)
inline constexpr const char* kBoardBrake = "unimoc.board.brake";
/// The board inputs allow the engage (power board present, gate supply above its engage limit).
/// Type: bit[1] (read-only)
inline constexpr const char* kBoardReady = "unimoc.board.ready";

/// Bus-off events of the CAN interfaces since start.
/// Type: natural32[1] (read-only)
inline constexpr const char* kCanBusOffCount = "unimoc.can.bus_off_count";

// ---- Traces (cymon, docs/cymon_integration_plan.md) ----
//
// The cymon services have no fixed port-IDs. The host tool finds them through
// uavcan.node.port.List and the `.type` registers.

/// Variable list of the traces. Data type: cymon.GetVariableList.0.1
/// Type: natural16[1] (read/write, persistent)
inline constexpr const char* kSrvCymonVariablesId = "uavcan.srv.cymon_variables.id";
/// Type name of the variable list service. Type: string (read-only)
inline constexpr const char* kSrvCymonVariablesType = "uavcan.srv.cymon_variables.type";

/// Capture limits. Data type: cymon.GetBufferInfo.0.1
/// Type: natural16[1] (read/write, persistent)
inline constexpr const char* kSrvCymonBufferInfoId = "uavcan.srv.cymon_buffer_info.id";
/// Type name of the buffer info service. Type: string (read-only)
inline constexpr const char* kSrvCymonBufferInfoType = "uavcan.srv.cymon_buffer_info.type";

/// Capture setup. Data type: cymon.SetupCapture.0.1
/// Type: natural16[1] (read/write, persistent)
inline constexpr const char* kSrvCymonSetupId = "uavcan.srv.cymon_setup.id";
/// Type name of the capture setup service. Type: string (read-only)
inline constexpr const char* kSrvCymonSetupType = "uavcan.srv.cymon_setup.type";

/// Arming of the capture trigger. Data type: cymon.ArmTrigger.0.1
/// Type: natural16[1] (read/write, persistent)
inline constexpr const char* kSrvCymonArmId = "uavcan.srv.cymon_arm.id";
/// Type name of the arm service. Type: string (read-only)
inline constexpr const char* kSrvCymonArmType = "uavcan.srv.cymon_arm.type";

/// Capture status and read-out. Data type: cymon.ReadSamples.0.1
/// Type: natural16[1] (read/write, persistent)
inline constexpr const char* kSrvCymonReadId = "uavcan.srv.cymon_read.id";
/// Type name of the read service. Type: string (read-only)
inline constexpr const char* kSrvCymonReadType = "uavcan.srv.cymon_read.type";

/// Trigger event of this node's captures. Data type: cymon.TriggerEvent.0.1
/// Type: natural16[1] (read/write, persistent)
inline constexpr const char* kPubCymonTriggerId = "uavcan.pub.cymon_trigger.id";
/// Type name of the trigger publication. Type: string (read-only)
inline constexpr const char* kPubCymonTriggerType = "uavcan.pub.cymon_trigger.type";

/// Trigger events of other nodes that trigger this node's armed capture.
/// Data type: cymon.TriggerEvent.0.1
/// Type: natural16[1] (read/write, persistent)
inline constexpr const char* kSubCymonTriggerId = "uavcan.sub.cymon_trigger.id";
/// Type name of the trigger subscription. Type: string (read-only)
inline constexpr const char* kSubCymonTriggerType = "uavcan.sub.cymon_trigger.type";

/// Hardware unique-ID of the node (MCU UID). Type: unstructured (read-only)
inline constexpr const char* kNodeUniqueId = "uavcan.node.unique_id";

/// True while register writes wait for a restart of the controller (they
/// need the drive disengaged; gains while engaged are applied at once).
/// Type: bit[1] (read-only)
inline constexpr const char* kSettingsPending = "unimoc.settings.pending";

// ---- Vehicle dynamics controller (apps/vdc, docs/system_plan.md section 5.3) ----
// The VDC keeps its registers in RAM: every start begins with the defaults
// of src/vdc/vdc_node.hpp (no settings storage yet).

/// Wheel command publication of the VDC (port-ID kSubWheelCommand of the drives).
/// Data type: unimoc.cart.WheelCommand.0.1
/// Type: natural16[1] (read-only)
inline constexpr const char* kPubWheelCommandId = "uavcan.pub.wheel_command.id";
/// Type name of the wheel command publication. Type: string (read-only)
inline constexpr const char* kPubWheelCommandType = "uavcan.pub.wheel_command.type";

/// Drive status subscription of the VDC (port-ID kPubDriveStatus of the drives).
/// Data type: unimoc.cart.DriveStatus.0.3
/// Type: natural16[1] (read-only)
inline constexpr const char* kSubDriveStatusId = "uavcan.sub.drive_status.id";
/// Type name of the drive status subscription. Type: string (read-only)
inline constexpr const char* kSubDriveStatusType = "uavcan.sub.drive_status.type";

/// Readiness publications of the VDC, one per wheel: kSubReadinessBase plus
/// the node-ID of the wheel's drive (unimoc.vehicle.drive_node_ids), kUnsetPortId
/// without a drive.
/// Data type: reg.udral.service.common.Readiness.0.1
/// Type: natural16[1] (read-only)
inline constexpr const char* kPubReadinessFrontLeftId = "uavcan.pub.readiness_front_left.id";
inline constexpr const char* kPubReadinessFrontRightId = "uavcan.pub.readiness_front_right.id";
inline constexpr const char* kPubReadinessRearLeftId = "uavcan.pub.readiness_rear_left.id";
inline constexpr const char* kPubReadinessRearRightId = "uavcan.pub.readiness_rear_right.id";
/// Type names of the readiness publications. Type: string (read-only)
inline constexpr const char* kPubReadinessFrontLeftType = "uavcan.pub.readiness_front_left.type";
inline constexpr const char* kPubReadinessFrontRightType = "uavcan.pub.readiness_front_right.type";
inline constexpr const char* kPubReadinessRearLeftType = "uavcan.pub.readiness_rear_left.type";
inline constexpr const char* kPubReadinessRearRightType = "uavcan.pub.readiness_rear_right.type";

/// Node-ID of the drive of each wheel (front left, front right, rear left,
/// rear right); 255: no drive on that wheel.
/// Type: natural8[4] (read/write)
inline constexpr const char* kVehicleDriveNodeIds = "unimoc.vehicle.drive_node_ids";

/// 1: the VDC arms its drives (readiness ENGAGED); 0: STANDBY.
/// Type: bit[1] (read/write)
inline constexpr const char* kVehicleEngage = "unimoc.vehicle.engage";

/// Total wheel torque the VDC distributes, positive forward [N m].
/// Type: real32[1] (read/write)
inline constexpr const char* kVehicleTorqueRequest = "unimoc.vehicle.torque_request";

/// Share of the torque request on the front axle, 0 to 1.
/// Type: real32[1] (read/write)
inline constexpr const char* kVehicleFrontShare = "unimoc.vehicle.front_share";

/// Rate of the wheel command [Hz].
/// Type: real32[1] (read/write)
inline constexpr const char* kVehicleCycleRate = "unimoc.vehicle.cycle_rate";

/// Rate of the readiness of each drive [Hz].
/// Type: real32[1] (read/write)
inline constexpr const char* kVehicleReadinessRate = "unimoc.vehicle.readiness_rate";

/// Age after which the drive status of a wheel counts as lost [s].
/// Type: real32[1] (read/write)
inline constexpr const char* kVehicleStatusTimeout = "unimoc.vehicle.status_timeout";

/// 1 per wheel whose drive follows the VDC (fresh status, engaged, no trip, not in limp-home).
/// Type: natural8[4] (read-only)
inline constexpr const char* kVehicleDriveAvailable = "unimoc.vehicle.drive_available";

/// Wheel speed of each drive status, cart frame [rad/s].
/// Type: real32[4] (read-only)
inline constexpr const char* kVehicleWheelSpeed = "unimoc.vehicle.wheel_speed";

/// Torque estimate of each drive status, cart frame [N m].
/// Type: real32[4] (read-only)
inline constexpr const char* kVehicleEstimatedTorque = "unimoc.vehicle.estimated_torque";

/// Torque of each wheel in the last wheel command [N m].
/// Type: real32[4] (read-only)
inline constexpr const char* kVehicleWheelTorque = "unimoc.vehicle.wheel_torque";

// The pedal map of the VDC (lib/vehicle/src/pedal_map.hpp). The VDC
// subscribes the pedal state on kSubPedalState (registers kSubPedalStateId
// and kSubPedalStateType, read-only on the VDC). Speeds are speeds of the
// cart [m/s]: the wheel speed of unimoc.cart.DriveStatus times the rolling
// radius kVehicleRollingRadius.

/// 1: the torque request comes from the pedal state (pedal map, gear,
/// speed limit); 0: from unimoc.vehicle.torque_request.
/// Type: bit[1] (read/write)
inline constexpr const char* kVehiclePedalControl = "unimoc.vehicle.pedal_control";

/// Age after which the pedal state counts as lost; the VDC then brakes gently [s].
/// Type: real32[1] (read/write)
inline constexpr const char* kVehiclePedalTimeout = "unimoc.vehicle.pedal_timeout";

/// Requested gear: -1 reverse, 0 neutral, 1 to 3 forward. A forward gear above
/// kVehicleGearRelease is refused; a gear of the other direction applies at standstill.
/// Type: integer8[1] (read/write)
inline constexpr const char* kVehicleGear = "unimoc.vehicle.gear";

/// Gear in effect (neutral while a change of direction waits for the standstill).
/// Type: integer8[1] (read-only)
inline constexpr const char* kVehicleActiveGear = "unimoc.vehicle.active_gear";

/// Highest released forward gear, 1 to 3. Volatile: back to 1 at every start;
/// set from the display or a phone. Lowering it lowers the gear at once.
/// Type: natural8[1] (read/write)
inline constexpr const char* kVehicleGearRelease = "unimoc.vehicle.gear_release";

/// Total wheel torque at the fully pressed drive pedal, every gear [N m].
/// Type: real32[1] (read/write)
inline constexpr const char* kVehicleDriveTorque = "unimoc.vehicle.drive_torque";

/// Total wheel torque at the fully pressed brake pedal, every gear [N m].
/// Type: real32[1] (read/write)
inline constexpr const char* kVehicleBrakeTorque = "unimoc.vehicle.brake_torque";

/// Speed limit of the reverse gear [m/s].
/// Type: real32[1] (read/write)
inline constexpr const char* kVehicleReverseSpeedLimit = "unimoc.vehicle.reverse.speed_limit";

/// Speed ramp of the reverse gear, 0: none [m/s^2].
/// Type: real32[1] (read/write)
inline constexpr const char* kVehicleReverseAcceleration = "unimoc.vehicle.reverse.acceleration";

/// Speed limit of the first gear [m/s].
/// Type: real32[1] (read/write)
inline constexpr const char* kVehicleGear1SpeedLimit = "unimoc.vehicle.gear1.speed_limit";

/// Speed ramp of the first gear, 0: none [m/s^2].
/// Type: real32[1] (read/write)
inline constexpr const char* kVehicleGear1Acceleration = "unimoc.vehicle.gear1.acceleration";

/// Speed limit of the second gear [m/s].
/// Type: real32[1] (read/write)
inline constexpr const char* kVehicleGear2SpeedLimit = "unimoc.vehicle.gear2.speed_limit";

/// Speed ramp of the second gear, 0: none [m/s^2].
/// Type: real32[1] (read/write)
inline constexpr const char* kVehicleGear2Acceleration = "unimoc.vehicle.gear2.acceleration";

/// Speed limit of the third gear [m/s].
/// Type: real32[1] (read/write)
inline constexpr const char* kVehicleGear3SpeedLimit = "unimoc.vehicle.gear3.speed_limit";

/// Speed ramp of the third gear, 0: none [m/s^2].
/// Type: real32[1] (read/write)
inline constexpr const char* kVehicleGear3Acceleration = "unimoc.vehicle.gear3.acceleration";

/// Speed of the cart: the mean wheel speed of the fresh drive reports times the rolling radius, cart frame
/// [m/s]. Type: real32[1] (read-only)
inline constexpr const char* kVehicleCartSpeed = "unimoc.vehicle.cart_speed";

/// Rolling radius of the wheels: ground travel per wheel radian [m/rad] (0.165 for the 4.00-6 tyre).
/// Type: real32[1] (read/write)
inline constexpr const char* kVehicleRollingRadius = "unimoc.vehicle.rolling_radius";

// The e-bike control of the VDC (CONFIG_UNIMOC_EBIKE, docs/ebike_plan.md):
// the crank torque and cadence sensor and the display (Kunteng protocol)
// feed the assist law; its torque is the torque request of the VDC. Only
// with the e-bike. Untuned starting values.

/// Role of the VDC firmware, fixed by the build: "cart" (wheel drives,
/// pedal unit, gears), "ebike" (CONFIG_UNIMOC_EBIKE).
/// Type: string (read-only)
inline constexpr const char* kVehicleRole = "unimoc.vehicle.role";

/// Cadence pulses per crank revolution (poles of the sensor ring), 2 to 64.
/// Type: uint8[1] (read/write)
inline constexpr const char* kVehicleEbikePulsesPerRev = "unimoc.vehicle.ebike.pulses_per_rev";

/// Rolling circumference of the wheel [m]; the wheel size of the display has to match it.
/// Type: real32[1] (read/write)
inline constexpr const char* kVehicleEbikeWheelCircumference = "unimoc.vehicle.ebike.wheel_circumference";

/// Revolutions of the drive's wheel speed per wheel revolution (1: hub motor).
/// Type: real32[1] (read/write)
inline constexpr const char* kVehicleEbikeGearRatio = "unimoc.vehicle.ebike.gear_ratio";

/// Series cells of the battery (battery bars of the display), 1 to 30.
/// Type: uint8[1] (read/write)
inline constexpr const char* kVehicleEbikeBatteryCells = "unimoc.vehicle.ebike.battery_cells";

/// Nominal battery voltage [V] the display is set to (24, 36, 48).
/// Type: uint8[1] (read/write)
inline constexpr const char* kVehicleEbikeNominalVoltage = "unimoc.vehicle.ebike.nominal_voltage";

/// Assist ratio (motor power / pedal power) of display level 1.
/// Type: real32[1] (read/write)
inline constexpr const char* kVehicleEbikeGain1 = "unimoc.vehicle.ebike.gain_1";

/// Assist ratio of display level 2.
/// Type: real32[1] (read/write)
inline constexpr const char* kVehicleEbikeGain2 = "unimoc.vehicle.ebike.gain_2";

/// Assist ratio of display level 3.
/// Type: real32[1] (read/write)
inline constexpr const char* kVehicleEbikeGain3 = "unimoc.vehicle.ebike.gain_3";

/// Assist ratio of display level 4.
/// Type: real32[1] (read/write)
inline constexpr const char* kVehicleEbikeGain4 = "unimoc.vehicle.ebike.gain_4";

/// Assist ratio of display level 5; levels 6 and 7 use it too.
/// Type: real32[1] (read/write)
inline constexpr const char* kVehicleEbikeGain5 = "unimoc.vehicle.ebike.gain_5";

/// The assist ratio grows with exp(pedal power / power_scale).
/// Type: real32[1] (read/write)
inline constexpr const char* kVehicleEbikePowerScale = "unimoc.vehicle.ebike.power_scale";

/// Upper limit of the total assist ratio.
/// Type: real32[1] (read/write)
inline constexpr const char* kVehicleEbikeMaxRatio = "unimoc.vehicle.ebike.max_ratio";

/// Motor torque per pedal torque at a standing motor (low-speed torque assist).
/// Type: real32[1] (read/write)
inline constexpr const char* kVehicleEbikeTorqueRatio = "unimoc.vehicle.ebike.torque_ratio";

/// Pedal torque below this gives no assist.
/// Type: real32[1] (read/write)
inline constexpr const char* kVehicleEbikeTorqueDeadband = "unimoc.vehicle.ebike.torque_deadband";

/// No assist below this crank speed.
/// Type: real32[1] (read/write)
inline constexpr const char* kVehicleEbikeMinCadence = "unimoc.vehicle.ebike.min_cadence";

/// The assist fades out over this motor speed range below the speed limit of the display.
/// Type: real32[1] (read/write)
inline constexpr const char* kVehicleEbikeSpeedTaper = "unimoc.vehicle.ebike.speed_taper";

/// Time to ramp the assist torque from zero to the torque limit.
/// Type: real32[1] (read/write)
inline constexpr const char* kVehicleEbikeRiseTime = "unimoc.vehicle.ebike.rise_time";

/// Time to ramp the assist torque from the torque limit to zero.
/// Type: real32[1] (read/write)
inline constexpr const char* kVehicleEbikeFallTime = "unimoc.vehicle.ebike.fall_time";

/// The drive stays engaged this long after the assist ended.
/// Type: real32[1] (read/write)
inline constexpr const char* kVehicleEbikeEngageHold = "unimoc.vehicle.ebike.engage_hold";

/// After a fault the pedals must stand still this long before the drives engage again.
/// Type: real32[1] (read/write)
inline constexpr const char* kVehicleEbikeRearmTime = "unimoc.vehicle.ebike.rearm_time";

/// Without a display request for this long the display counts as lost: no assist.
/// Type: real32[1] (read/write)
inline constexpr const char* kVehicleEbikeDisplayTimeout = "unimoc.vehicle.ebike.display_timeout";

/// Torque sensor reading at zero load [N m]: the start value of the offset the pedal observer learns
/// while the crank stands still (docs/ebike_plan.md, section 4).
/// Type: real32[1] (read/write)
inline constexpr const char* kVehicleEbikeTorqueOffset = "unimoc.vehicle.ebike.torque_offset";

}  // namespace reg

// ============================================================================
// Cyphal subject port IDs
// ============================================================================
//
// These are the *default* port IDs.  Each is also a port-ID register
// (uavcan.sub.<name>.id or uavcan.pub.<name>.id) so they can be reconfigured
// at runtime without firmware changes.
//
// Convention:
//   UNSET_PORT_ID  — a port ID of 65535 means the port is disabled.
//   Subject names follow snake_case and map to the Cyphal data type used.
// ============================================================================

/// Port ID value meaning "port not configured / disabled".
inline constexpr uint16_t kUnsetPortId = 0xFFFFU;

/// Largest Cyphal service-ID (0..255 unregulated, 256..511 regulated).
inline constexpr uint16_t kMaxServiceId = 511U;

/// Value of `uavcan.sub.readiness.id` meaning "follows the node-ID": the drive
/// subscribes `kSubReadinessBase + node-ID`, so every drive of a bus can be
/// armed alone (the factory default; docs/gui_plan.md, section 5).
inline constexpr uint16_t kReadinessFollowsNodeId = 0xFFFEU;

/// First readiness subject of the node-ID scheme: 1024 to 1151 for the CAN
/// node-IDs 0 to 127, clear of the other default port-IDs.
inline constexpr uint16_t kSubReadinessBase = 1024U;

/// The readiness subject a drive subscribes: the configured one, or for
/// `kReadinessFollowsNodeId` the subject of its node-ID (`kUnsetPortId` while
/// the node has none, before a plug-and-play allocation).
[[nodiscard]] constexpr uint16_t EffectiveReadinessId(const uint16_t configured,
                                                      const uint8_t node_id) noexcept {
  if (configured != kReadinessFollowsNodeId) {
    return configured;
  }
  return (node_id <= 127U) ? static_cast<uint16_t>(kSubReadinessBase + node_id) : kUnsetPortId;
}

/// Bits of the vendor-specific status code of the heartbeat (docs/gui_plan.md,
/// section 3). Bits 0 to 2 hold the power stage state (`hardware::PowerStageState`).
namespace vendor_status {
inline constexpr uint8_t kPowerStageMask = 0x07U;
/// The drive is ENGAGED.
inline constexpr uint8_t kEngaged = 0x08U;
/// An overcurrent or overvoltage trip is latched; STANDBY or ENGAGED clears it.
inline constexpr uint8_t kTripLatched = 0x10U;
/// EMERGENCY_STOP is latched until a restart.
inline constexpr uint8_t kEmergencyStop = 0x20U;
/// Settings wait for the disengage (`unimoc.settings.pending`).
inline constexpr uint8_t kSettingsPending = 0x40U;
/// Local control: the drive engages by itself (e-bike); a bus ENGAGED does not engage it.
inline constexpr uint8_t kLocalControl = 0x80U;
}  // namespace vendor_status

/// @defgroup sub_ports Subscriber (input) subjects — setpoints received by UNIMOC
/// @{

/// Torque setpoint [N m]; the drive converts it to i_q (PMSM torque constant).
/// Data type: uavcan.si.unit.torque.Scalar.1.0
/// Register: `uavcan.sub.torque_setpoint.id`
inline constexpr uint16_t kSubTorqueSetpoint = 100U;

/// Speed (mechanical angular velocity) setpoint [rad/s].
/// Data type: uavcan.si.unit.angular_velocity.Scalar.1.0
/// Register: `uavcan.sub.speed_setpoint.id`
inline constexpr uint16_t kSubSpeedSetpoint = 101U;

/// Position setpoint [rad], referenced to home.
/// Data type: uavcan.si.unit.angle.Scalar.1.0
/// Register: `uavcan.sub.position_setpoint.id`
inline constexpr uint16_t kSubPositionSetpoint = 102U;

/// Legacy explicit control mode selection: 0=TORQUE, 1=SPEED, 2=POSITION.
/// UDRAL servo mode selection should follow setpoint field precedence instead.
/// Data type: uavcan.primitive.scalar.Natural8.1.0 (legacy)
/// Register: `uavcan.sub.control_mode.id`
inline constexpr uint16_t kSubControlMode = 103U;

/// EESM field current setpoint [A]; overrides the drive's field current while fresh.
/// Data type: uavcan.si.unit.electric_current.Scalar.1.0
/// Register: `uavcan.sub.excitation_setpoint.id`
inline constexpr uint16_t kSubExcitationSetpoint = 104U;

/// EESM: the state of the excitation module.
/// Data type: unimoc.excitation.Status.0.1
/// Register: `uavcan.sub.excitation_status.id`
inline constexpr uint16_t kSubExcitationStatus = 113U;

// Readiness (arming) of the drive, reg.udral.service.common.Readiness.0.1, register
// `uavcan.sub.readiness.id`: no fixed default; it follows the node-ID
// (kReadinessFollowsNodeId, kSubReadinessBase, EffectiveReadinessId() above).

/// d/q current setpoint.
/// Data type: unimoc.drive.CurrentSetpoint.0.1
/// Register: `uavcan.sub.current_setpoint.id`
inline constexpr uint16_t kSubCurrentSetpoint = 107U;

/// UDRAL servo setpoint (mechanical position, speed or torque).
/// Data type: reg.udral.physics.dynamics.rotation.Planar.0.1
/// Register: `uavcan.sub.servo_setpoint.id`
inline constexpr uint16_t kSubServoSetpoint = 108U;

// Homing starts with ExecuteCommand cmd::kCmdStartHoming (subject 105 held
// the former homing trigger, never subscribed).

/// Wheel command of the vehicle dynamics controller.
/// Data type: unimoc.cart.WheelCommand.0.1
/// Register: `uavcan.sub.wheel_command.id`
inline constexpr uint16_t kSubWheelCommand = 110U;

/// Pedals of the pedal unit (limp-home mode).
/// Data type: unimoc.cart.PedalState.0.1
/// Register: `uavcan.sub.pedal_state.id`
inline constexpr uint16_t kSubPedalState = 111U;

/// Battery state and current limits of the BMS.
/// Data type: unimoc.cart.BatteryStatus.0.1
/// Register: `uavcan.sub.battery_status.id`
inline constexpr uint16_t kSubBatteryStatus = 112U;

/// @}

/// @defgroup pub_ports Publisher (output) subjects — telemetry from UNIMOC
/// @{

/// Estimated rotor electrical angle [rad].
/// Data type: uavcan.si.unit.angle.Scalar.1.0
/// Register: `uavcan.pub.rotor_angle.id`
inline constexpr uint16_t kPubRotorAngle = 200U;

/// Estimated electrical angular velocity [rad/s].
/// Data type: uavcan.si.unit.angular_velocity.Scalar.1.0
/// Register: `uavcan.pub.rotor_speed.id`
inline constexpr uint16_t kPubRotorSpeed = 201U;

/// Absolute shaft position [rad], referenced to home.
/// Data type: uavcan.si.unit.angle.Scalar.1.0
/// Register: `uavcan.pub.shaft_position.id`
inline constexpr uint16_t kPubShaftPosition = 202U;

/// In-position flag.
/// Data type: uavcan.primitive.scalar.Bit.1.0
/// Register: `uavcan.pub.in_position.id`
inline constexpr uint16_t kPubInPosition = 203U;

/// Homing state: 0=IDLE, 1=SEARCHING, 2=ZEROING, 3=DONE, 4=FAULT, on every
/// change, at 2 Hz while searching and 0.5 Hz otherwise.
/// Data type: uavcan.primitive.scalar.Natural8.1.0
/// Register: `uavcan.pub.homing_state.id`
inline constexpr uint16_t kPubHomingState = 204U;

/// DC-link voltage [V].
/// Data type: uavcan.si.unit.voltage.Scalar.1.0
/// Register: `uavcan.pub.dc_voltage.id`
inline constexpr uint16_t kPubDcVoltage = 205U;

/// Phase current magnitude [A].
/// Data type: uavcan.si.unit.electric_current.Scalar.1.0
/// Register: `uavcan.pub.phase_current.id`
inline constexpr uint16_t kPubPhaseCurrent = 206U;

/// Estimated rotor excitation current î_f [A] (EESM only).
/// Data type: uavcan.si.unit.electric_current.Scalar.1.0
/// Register: `uavcan.pub.excitation_current.id`
inline constexpr uint16_t kPubExcitationCurrent = 207U;

/// Current-controller trace.
/// Data type: unimoc.drive.Telemetry.0.1
/// Register: `uavcan.pub.telemetry.id`
inline constexpr uint16_t kPubTelemetry = 212U;

/// Plant state of the native_sim drive (simulation truth).
/// Data type: unimoc.sim.Plant.0.1
/// Register: `uavcan.pub.sim_plant.id` (native_sim only, not persistent)
inline constexpr uint16_t kPubSimPlant = 213U;

/// State of the drive for the vehicle dynamics controller.
/// Data type: unimoc.cart.DriveStatus.0.3
/// Register: `uavcan.pub.drive_status.id`
inline constexpr uint16_t kPubDriveStatus = 214U;

/// State of the commissioning procedure (startup aid, motor identification).
/// Data type: unimoc.drive.CommissioningStatus.0.1
/// Register: `uavcan.pub.commissioning.id`
inline constexpr uint16_t kPubCommissioning = 215U;

/// EESM: field current command to the excitation module.
/// Data type: unimoc.excitation.Command.0.1
/// Register: `uavcan.pub.excitation_command.id`
inline constexpr uint16_t kPubExcitationCommand = 216U;

/// @}

/// @defgroup trace_ports Trace services (cymon), unregulated service-IDs
/// @{

/// Register: `uavcan.srv.cymon_variables.id` (cymon.GetVariableList.0.1)
inline constexpr uint16_t kSrvCymonVariables = 120U;
/// Register: `uavcan.srv.cymon_buffer_info.id` (cymon.GetBufferInfo.0.1)
inline constexpr uint16_t kSrvCymonBufferInfo = 121U;
/// Register: `uavcan.srv.cymon_setup.id` (cymon.SetupCapture.0.1)
inline constexpr uint16_t kSrvCymonSetup = 122U;
/// Register: `uavcan.srv.cymon_arm.id` (cymon.ArmTrigger.0.1)
inline constexpr uint16_t kSrvCymonArm = 123U;
/// Register: `uavcan.srv.cymon_read.id` (cymon.ReadSamples.0.1)
inline constexpr uint16_t kSrvCymonRead = 124U;

/// @}

// ============================================================================
// Execute Command — uavcan.node.ExecuteCommand.1.1
// ============================================================================
//
// The ExecuteCommand service (fixed service-ID 435 per Cyphal specification
// §5.3.4) lets a network manager send a command to this node.
//
// Response status codes
// ---------------------
// The response `status` field uses the values below.  Any code not listed
// here is vendor-specific and may carry additional meaning.
//
// Standard command codes
// ----------------------
// Codes 0xFF00..0xFFFF are reserved by the Cyphal specification; all other
// values below 0x8000 are vendor-specific and available to UNIMOC.
//
// Retired vendor codes (0x0001..0x01FF)
// --------------------------------------
// The former CMD_GET_* and CMD_MEASURE_* codes, never implemented; they are
// not reused, an old client gets STATUS_BAD_COMMAND.
//
// Commissioning commands (0x0200..0x02FF)
// ---------------------------------------
// The startup aid and the motor identification take their actions as
// ExecuteCommand (COMMAND_* of unimoc.drive.CommissioningStatus.0.1: start,
// continue with a confirmation, a meter reading, abort, apply); the answer
// says at once whether the action was taken, with the reason in `output`.
// Progress and completion are the status message on kPubCommissioning; the
// measured values are registers (docs/motor_identification_plan.md, 5.4).
//
// Diagnostics commands (0x0300..0x03FF)
// -------------------------------------
// Actions on the diagnostics of the drive, allowed in every state; the
// values themselves stay read-only registers.
//
// Motion commands (0x0400..0x04FF)
// --------------------------------
// One-shot motions of the engaged drive; the answer says whether the motion
// started (the reason of a refusal in `output`), the progress is a status
// subject. Enabling stays on the readiness subject.
// ============================================================================

/// @defgroup exec_commands uavcan.node.ExecuteCommand constants
/// @{

namespace cmd {

// -------------------------------------------------------------------------
// Response status codes (uavcan.node.ExecuteCommand.1.1 Response.status)
// -------------------------------------------------------------------------

/// The command was accepted and is being executed (or has completed).
inline constexpr uint8_t kStatusSuccess = 0U;

/// The command could not be started or did not reach its outcome.
inline constexpr uint8_t kStatusFailure = 1U;

/// The command was denied for lack of authorization.
inline constexpr uint8_t kStatusNotAuthorized = 2U;

/// The command code is unknown to or not supported by this node.
inline constexpr uint8_t kStatusBadCommand = 3U;

/// The supplied parameter is out of range or malformed.
inline constexpr uint8_t kStatusBadParameter = 4U;

/// The node is not in a state that allows the command (e.g. the drive is
/// engaged when a flash save is requested).
inline constexpr uint8_t kStatusBadState = 5U;

/// The command should have succeeded but an unexpected failure occurred.
inline constexpr uint8_t kStatusInternalError = 6U;

// -------------------------------------------------------------------------
// Standard Cyphal execute command codes (Cyphal specification §5.3.4)
// -------------------------------------------------------------------------

/// Restart the node.
inline constexpr uint16_t kCommandRestart = 65535U;

/// Power off the node.
inline constexpr uint16_t kCommandPowerOff = 65534U;

/// Begin a software update via the Cyphal file-transfer protocol.
inline constexpr uint16_t kCommandBeginSoftwareUpdate = 65533U;

/// Reset all persistent parameters to factory defaults and restart.
inline constexpr uint16_t kCommandFactoryReset = 65532U;

/// Stop the motor immediately (coast to a stop, disarm the drive).
inline constexpr uint16_t kCommandEmergencyStop = 65531U;

/// Persist all current register values to non-volatile memory.
inline constexpr uint16_t kCommandStorePersistentStates = 65530U;

// -------------------------------------------------------------------------
// Vendor-specific diagnostics commands
// -------------------------------------------------------------------------

/// Start new run time statistics of `unimoc.timing.*` (min, mean, max and
/// count); the overrun counters keep counting. The parameter is ignored.
inline constexpr uint16_t kCmdResetTiming = 0x0300U;

// -------------------------------------------------------------------------
// Vendor-specific motion commands
// -------------------------------------------------------------------------

/// Start a homing run: the shaft runs at `unimoc.control.pos.homing_speed`
/// against its stop, where `unimoc.control.pos.homing_current` ends the
/// search and the position becomes zero. Only engaged in position control;
/// the state is kPubHomingState. The parameter is ignored.
inline constexpr uint16_t kCmdStartHoming = 0x0400U;

}  // namespace cmd

/// @}

}  // namespace unimoc::cyphal
