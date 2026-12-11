"""GR6 motor/pump/ultrasonic firmware - Raspberry Pi Pico (MicroPython)

Replaces drive/firmware/arduino/GR6_motor.ino. Same wire protocol (see
drive/protocol.py) so the Pi side needs no changes beyond serial_port in
config.yaml - control loop, PID gains, deadband/stiction handling and
the telemetry round-robin are all ported line-for-line from the Arduino
version, with two known copy/paste bugs fixed along the way (see
drive-prd.md's "Ported from Arduino" section):
  - RM_setMotorSpeed() was deadbanding against LM_Db instead of RM_Db.
  - The right motor's filtered D-term was decaying with LM_Ka instead
    of RM_Ka.
Both were silent while LM/RM gains defaulted equal - fixed here since
this is a fresh port, not a requirement to reproduce.

New for this board (see gr6_pins.py):
  - PIN_12V_PWR_EN latched high immediately, before anything else runs -
    this is what keeps 12V_PWR alive after the wake button is released.
  - PIN_MOTOR_STBY held high - the TB6612 driver chips (replacing the
    L298 module) are in standby until this is driven high.
  - Ultrasonics moved from the Arduino's analog pins onto the
    USR_1..USR_5 breakout (USR_6 spare, unused).
  - PIN_PUMP2_EN defined and driven low (off) at startup for a future
    second pump/device - no command wired to it yet.
"""

import select
import sys
import time

from machine import ADC, PWM, Pin, time_pulse_us

import gr6_pins as pins

VERSION = "261211#2.GR6"

# ---- Power latch: first thing we do, full stop ----
pwr_en = Pin(pins.PWR_12V_EN, Pin.OUT)
pwr_en.value(1)
pwr_off_at_ms = None  # time.ticks_ms() target set by a P_OFF command - see user_command()/main()
pwr_cut_logged = False

# ---- Power-event log in the Pico's own flash (diagnostic, 2026-11-28) ----
# "Power off robot" stopped cutting power: every link works when tested
# with the Pi running, so something happens as the Pi halts - a Pico
# restart (which re-latches GPIO6 high and forgets the armed timer) or a
# firmware crash. This keeps a short record across restarts: each boot
# with its reset cause, P_OFF armed, the cut firing, and any exception
# that stops main(). Read it with: mpremote fs cat :powerlog.txt
POWER_LOG = "powerlog.txt"
POWER_LOG_MAX_BYTES = 4000


def power_log(msg):
    try:
        try:
            import os
            if os.stat(POWER_LOG)[6] > POWER_LOG_MAX_BYTES:
                os.rename(POWER_LOG, POWER_LOG + ".old")
        except OSError:
            pass  # no log yet
        with open(POWER_LOG, "a") as f:
            f.write("%d %s\n" % (time.ticks_ms(), msg))
    except Exception:
        pass  # never let logging take the firmware down


import machine as _machine  # noqa: E402
power_log("boot version=%s reset_cause=%d" % (VERSION, _machine.reset_cause()))

# ---- Battery voltage sense ----
vbatt_adc = ADC(pins.VBATT_SENSE_PIN)

# ---- Spare second pump/device output - off, unused for now ----
pump2_en = Pin(pins.PUMP2_EN, Pin.OUT)
pump2_en.value(0)

# ---- Motor driver ----
# "DRV8871": two single-channel DRV8871 modules hand-wired to the
#   TB6612 socket's IN1/IN2 pins (fitted 2026-11-28, after the TB6612
#   burnt out 2026-11-05). No PWM or standby pin: speed is PWM on IN1/IN2
#   themselves, and the chip regulates motor current to the limit set by
#   its ILIM resistor (~2 A on these modules), so a jammed wheel can no
#   longer pull the motor's full stall current through the board.
# "TB6612": the board's original single TB6612FNG (IN1/IN2 direction,
#   separate PWM pin, shared STBY). Kept so a replacement TB6612 can go
#   back in without a code change.
MOTOR_DRIVER = "DRV8871"
MOTOR_PWM_HZ = 20000  # above audible range; fine for both drivers

if MOTOR_DRIVER == "TB6612":
    motor_stby = Pin(pins.MOTOR_STBY, Pin.OUT)
    motor_stby.value(1)  # driver is in standby until this goes high

    LM_IN1 = Pin(pins.LM_IN1, Pin.OUT)
    LM_IN2 = Pin(pins.LM_IN2, Pin.OUT)
    LM_PWM = PWM(Pin(pins.LM_PWM))
    LM_PWM.freq(MOTOR_PWM_HZ)

    RM_IN1 = Pin(pins.RM_IN1, Pin.OUT)
    RM_IN2 = Pin(pins.RM_IN2, Pin.OUT)
    RM_PWM = PWM(Pin(pins.RM_PWM))
    RM_PWM.freq(MOTOR_PWM_HZ)
elif MOTOR_DRIVER == "DRV8871":
    # All four IN pins are PWM outputs. RP2040 slices: GPIO10/11 share
    # slice 5 (same frequency anyway), GPIO13 is 6B and GPIO14 is 7A, so
    # no pin shares a channel with another.
    def _drv_in(gpio):
        p = PWM(Pin(gpio))
        p.freq(MOTOR_PWM_HZ)
        p.duty_u16(0)
        return p

    LM_IN1 = _drv_in(pins.LM_IN1)
    LM_IN2 = _drv_in(pins.LM_IN2)
    RM_IN1 = _drv_in(pins.RM_IN1)
    RM_IN2 = _drv_in(pins.RM_IN2)
    LM_PWM = RM_PWM = None
else:
    raise ValueError("Unknown MOTOR_DRIVER %r" % MOTOR_DRIVER)

# ---- Pump 1 ----
pump1_en = Pin(pins.PUMP1_EN, Pin.OUT)
pump1_en.value(0)
wp_state = 0

# ---- Ultrasonic sensors: USR_1..USR_5, single-pin trigger+echo (SR04,
# 3.3V-compatible) - USR_6 is spare, unused. ----
ULTRASONIC_PINS = [pins.USR_1, pins.USR_2, pins.USR_3, pins.USR_4, pins.USR_5]

# ---- Encoders ----
LM_ENC_A = Pin(pins.LM_ENC_A, Pin.IN, Pin.PULL_UP)
LM_ENC_B = Pin(pins.LM_ENC_B, Pin.IN, Pin.PULL_UP)
RM_ENC_A = Pin(pins.RM_ENC_A, Pin.IN, Pin.PULL_UP)
RM_ENC_B = Pin(pins.RM_ENC_B, Pin.IN, Pin.PULL_UP)

LM_position = 0
RM_position = 0

# Direction decode: see NOTES.md "Adaptive (ratio-based) decode
# (2026-08-30)". Alternation order (A,B,A,B,...) by itself carries no
# direction information - it happens every cycle regardless of which
# way the wheel is turning, since these are two phase-offset unipolar
# sensors, not overlapping ~50%-duty channels. What's actually
# asymmetric is the GAP: ~45 degrees (short) vs ~135 degrees (long, the
# wrap-around) - only the short transition reveals which channel is
# really leading, so only it is counted; the long one is skipped to
# avoid double-counting/flip-flop. The short:long ratio (~1:3) holds at
# any speed, but the absolute durations scale directly with speed - a
# fixed microsecond cutoff had a hard cliff below ~56 rises/s (reported
# exactly zero despite real motion). Classifying each transition
# against the PREVIOUS transition's duration instead (short = under
# ENC_RATIO of it) removed that cliff entirely - bench-confirmed
# accurate at every speed down to each motor's own stall point, with
# no absolute number baked in.
ENC_RATIO = 0.5
ENC_STALE_GAP_US = 1_000_000  # idle this long - nothing to compare against, same as a fresh start

_lm_last_channel = None
_lm_last_time = 0
_lm_prev_dt = None
_rm_last_channel = None
_rm_last_time = 0
_rm_prev_dt = None


def _lm_encoder_edge(channel):
    global LM_position, _lm_last_channel, _lm_last_time, _lm_prev_dt
    now = time.ticks_us()
    if _lm_last_channel is None:
        _lm_last_channel = channel
        _lm_last_time = now
        return
    dt = time.ticks_diff(now, _lm_last_time)
    if dt > ENC_STALE_GAP_US:
        _lm_prev_dt = None
    elif channel != _lm_last_channel and _lm_prev_dt is not None:
        if dt < ENC_RATIO * _lm_prev_dt:
            if _lm_last_channel == "A" and channel == "B":
                LM_position -= 1
            else:
                LM_position += 1
    if channel != _lm_last_channel:
        _lm_prev_dt = dt
    _lm_last_channel = channel
    _lm_last_time = now


def _lm_enc_a_isr(pin):
    _lm_encoder_edge("A")


def _lm_enc_b_isr(pin):
    _lm_encoder_edge("B")


# Sign confirmed on real amundsen hardware 2026-08-29 (see NOTES.md's
# "Sign convention confirmed on real hardware") after the motor lead
# polarity was swapped on both motors - LM needs the mirrored
# convention and RM the plain one, opposite of the original guess.
def _rm_encoder_edge(channel):
    global RM_position, _rm_last_channel, _rm_last_time, _rm_prev_dt
    now = time.ticks_us()
    if _rm_last_channel is None:
        _rm_last_channel = channel
        _rm_last_time = now
        return
    dt = time.ticks_diff(now, _rm_last_time)
    if dt > ENC_STALE_GAP_US:
        _rm_prev_dt = None
    elif channel != _rm_last_channel and _rm_prev_dt is not None:
        if dt < ENC_RATIO * _rm_prev_dt:
            if _rm_last_channel == "A" and channel == "B":
                RM_position += 1
            else:
                RM_position -= 1
    if channel != _rm_last_channel:
        _rm_prev_dt = dt
    _rm_last_channel = channel
    _rm_last_time = now


def _rm_enc_a_isr(pin):
    _rm_encoder_edge("A")


def _rm_enc_b_isr(pin):
    _rm_encoder_edge("B")


# ---- Alternate decode: true quadrature (for bipolar Hall sensors) ----
# The ratio decode above exists because the current unipolar A3144s only
# trigger on one pole, giving narrow asymmetric pulses with no real phase
# relationship between A and B. Bipolar sensors (e.g. SS41F) trigger on
# both poles, giving a real ~50%-duty square wave on each channel with a
# genuine 90-degree phase offset - at that point the Arduino's original
# decode (GR6_motor.ino's LM/RM_encoderISR: interrupt on A's CHANGE,
# compare A's and B's instantaneous levels) applies directly and is
# simpler/more robust than the ratio hack. Ported here so the swap is
# just flipping ENCODER_MODE below, once wired.
#
# Sign confirmed on real amundsen hardware 2026-08-31, with the SS41F
# bipolar sensors fitted: both wheels moved forward by hand gave equal-
# sign, negative position on both LM and RM - a uniform flip on both
# functions was needed, unlike the old unipolar ratio decode's
# asymmetric "LM mirrored, RM plain" convention (that was a property of
# the old sensors'/decode's own wiring, not something that carries over
# to a different decode path and different physical sensors).
def _lm_enc_a_isr_quadrature(pin):
    global LM_position
    if LM_ENC_A.value() == LM_ENC_B.value():
        LM_position += 1
    else:
        LM_position -= 1


def _rm_enc_a_isr_quadrature(pin):
    global RM_position
    if RM_ENC_A.value() == RM_ENC_B.value():
        RM_position -= 1
    else:
        RM_position += 1


ENCODER_MODE = "quadrature"  # bipolar (SS41F) Hall sensors fitted 2026-08-31 - "ratio" (the old unipolar A3144 hack) kept above for reference/rollback only
if ENCODER_MODE == "ratio":
    LM_ENC_A.irq(trigger=Pin.IRQ_RISING, handler=_lm_enc_a_isr)
    LM_ENC_B.irq(trigger=Pin.IRQ_RISING, handler=_lm_enc_b_isr)
    RM_ENC_A.irq(trigger=Pin.IRQ_RISING, handler=_rm_enc_a_isr)
    RM_ENC_B.irq(trigger=Pin.IRQ_RISING, handler=_rm_enc_b_isr)
else:
    LM_ENC_A.irq(trigger=Pin.IRQ_RISING | Pin.IRQ_FALLING, handler=_lm_enc_a_isr_quadrature)
    RM_ENC_A.irq(trigger=Pin.IRQ_RISING | Pin.IRQ_FALLING, handler=_rm_enc_a_isr_quadrature)

# ---- Control loop constants ----
CTRL_LOOP_STEP_MS = 100
dt = CTRL_LOOP_STEP_MS / 1000.0
cf = 1.0 / dt

LM_Kp, RM_Kp = 1.0, 1.0
LM_Ki, RM_Ki = 3.0, 3.0
LM_Kd, RM_Kd = 0.0, 0.0
LM_Kf, RM_Kf = 0.0, 0.0
LM_Ka, RM_Ka = 0.9, 0.9
LM_Kb, RM_Kb = 0.6, 0.6
LM_Mi, RM_Mi = 150.0, 150.0
LM_Mj, RM_Mj = -50.0, -50.0
LM_Id, RM_Id = 0.97, 0.97
LM_Db, RM_Db = 5, 5
LM_Am, RM_Am = 100.0 * dt, 100.0 * dt

prevLM_pos, prevRM_pos = 0, 0
filtLM_vel, filtRM_vel = 0.0, 0.0
prev_errLM, prev_errRM = 0.0, 0.0
filtLM_dErr, filtRM_dErr = 0.0, 0.0
integralLM, integralRM = 0.0, 0.0
ctrlEnabled = 0

MotorMax = 250.0

LM_target_setvel, RM_target_setvel = 0.0, 0.0
LM_setvel, RM_setvel = 0.0, 0.0

# Dead-man timeouts. Motors stop if no SV arrives for SV_TIMEOUT_MS.
# Was 2000 ms (shared with the pump) until 2026-11-29: when the USB
# wifi dongle's driver fails it stalls drive's serial writes for ~1 s,
# and the Pico kept running the last command - in a tight turn that
# overshot the heading by 70-95 deg and aborted the job (4 Nov, 29 Nov).
# navigate sends SV at 10 Hz and the jog pages every 150 ms, so 500 ms
# allows a few missed commands. The pump only waters, so it keeps 2 s.
SV_TIMEOUT_MS = 500
PUMP_TIMEOUT_MS = 2000
TimeSpeedLastCommand = 0
TimePumpLastCommand = 0

whichUpdate = 1
whichControlUpdate = 1


def clamp(v, lo, hi):
    return lo if v < lo else hi if v > hi else v


def set_motor_speed(motor_speed, in1, in2, pwm, deadband):
    abs_speed = abs(motor_speed)
    if abs_speed <= deadband:
        abs_speed = 0
    elif abs_speed < 30:
        abs_speed += 30  # overcome stiction
    if abs_speed > MotorMax:
        abs_speed = MotorMax

    if MOTOR_DRIVER == "DRV8871":
        _drv8871_drive(abs_speed, motor_speed > 0, in1, in2)
    else:
        _tb6612_drive(abs_speed, motor_speed > 0, in1, in2, pwm)
    return abs_speed if motor_speed >= 0 else -abs_speed


def _drv8871_drive(abs_speed, forward, in1, in2):
    # DRV8871 truth table: IN1=1,IN2=0 forward; 0,1 reverse; 1,1 brake
    # (slow decay); 0,0 coast (and sleep, after ~1 ms).
    #
    # Slow-decay PWM: hold one input high and pulse the other, so the
    # off-part of each cycle brakes. This is what the TB6612 did between
    # its PWM pulses, so duty -> speed (and the PID tuning) should carry
    # over roughly unchanged. Duty 0 on both = coast, same stop as the
    # TB6612 path.
    if abs_speed == 0:
        in1.duty_u16(0)
        in2.duty_u16(0)
        return
    brake = 65535 - int(abs_speed * 65535 / 255)
    if forward:
        in1.duty_u16(65535)  # 65535 = held high on the rp2 port
        in2.duty_u16(brake)
    else:
        in1.duty_u16(brake)
        in2.duty_u16(65535)


def _tb6612_drive(abs_speed, forward, in1, in2, pwm):
    # A genuine third case for stop matters on this board: TB6612's
    # truth table defines IN1=L,IN2=H (or H,L) with PWM=L as an active
    # short brake, not coast - only IN1=L,IN2=L is true stop (outputs
    # off). The old L298 board never needed this distinction, since its
    # separate Enable pin cut power regardless of IN1/IN2 whenever PWM
    # was 0 - see NOTES.md "Stop now coasts instead of braking".
    if abs_speed == 0:
        in1.value(0)
        in2.value(0)
    elif forward:
        in1.value(1)
        in2.value(0)
    else:
        in1.value(0)
        in2.value(1)

    pwm.duty_u16(int(abs_speed * 65535 / 255))


def lm_set_motor_speed(motor_speed):
    return set_motor_speed(motor_speed, LM_IN1, LM_IN2, LM_PWM, LM_Db)


def rm_set_motor_speed(motor_speed):
    return set_motor_speed(motor_speed, RM_IN1, RM_IN2, RM_PWM, RM_Db)


# ---- Stall cutoff (added 2026-11-28) ----
# The TB6612 died 2026-11-05 after a stone jammed a wheel: the speed loop
# saw zero speed and wound the PWM up to full against a motor that
# couldn't turn. navigate's own "stuck?" check takes ~5 s, far too slow
# to protect hardware. So: if a motor is being driven at
# >= STALL_MIN_PWM and its encoder hasn't moved STALL_MIN_COUNTS for
# STALL_CUTOFF_MS, cut BOTH motors (one wheel alone would just pivot the
# robot round the jammed one) and latch a fault. The fault holds -
# nonzero SV commands are ignored - until the next stop (SV 0 0, which
# navigate sends on every stop/abort, or the command timeout). Reported
# as "SF <left> <right>" (1 = that side tripped), sent at once when it
# trips or clears and every telemetry cycle while it's set.
#
# STALL_CUTOFF_MS was 500 until 2026-12-10: it tripped on ordinary starts
# on gravel, where the speed loop takes ~1 s to wind the PWM up enough to
# break a wheel free (Ben: "it gives up a little easily"). 1500 ms still
# catches a real jam; the DRV8871s' ~2 A current limit makes the longer
# stall safe for the hardware.
#
# Slowest legitimate speed this still allows: 2 counts in 1.5 s = 1.3
# counts/s, ~0.5 cm/s at 261 counts/m.
STALL_MIN_PWM = 60
STALL_MIN_COUNTS = 2
STALL_CUTOFF_MS = 1500
STALL_TICKS = STALL_CUTOFF_MS // CTRL_LOOP_STEP_MS

LM_stall_ticks, RM_stall_ticks = 0, 0
LM_stall_anchor, RM_stall_anchor = 0, 0
LM_stall_fault, RM_stall_fault = 0, 0


def _stall_ticks(applied_pwm, position, anchor, ticks):
    """One control tick of one side's stall timer -> (ticks, anchor)."""
    if abs(applied_pwm) < STALL_MIN_PWM or abs(position - anchor) >= STALL_MIN_COUNTS:
        return 0, position
    return ticks + 1, anchor


def stall_check(applied_lm, applied_rm):
    """Returns True if this tick tripped the cutoff."""
    global LM_stall_ticks, RM_stall_ticks, LM_stall_anchor, RM_stall_anchor
    global LM_stall_fault, RM_stall_fault
    LM_stall_ticks, LM_stall_anchor = _stall_ticks(applied_lm, LM_position, LM_stall_anchor, LM_stall_ticks)
    RM_stall_ticks, RM_stall_anchor = _stall_ticks(applied_rm, RM_position, RM_stall_anchor, RM_stall_ticks)
    lm_trip = LM_stall_ticks >= STALL_TICKS
    rm_trip = RM_stall_ticks >= STALL_TICKS
    if not (lm_trip or rm_trip):
        return False
    LM_stall_fault = 1 if lm_trip else 0
    RM_stall_fault = 1 if rm_trip else 0
    motors_off()
    send_int("SF", LM_stall_fault, RM_stall_fault)
    return True


# ---- Breakaway boost (added 2026-12-11) ----
# On 2026-12-11 a stone stopped the right wheel mid-turn: the speed loop
# raised its PWM only by the integrator, ~40/s at a 0.1 m/s command
# (Ki 1.5), so it reached 120 of 250 before the 1.5 s cutoff gave up -
# the wheel wasn't hard to turn by hand. How fast the integrator winds up
# scales with the commanded speed and with Ki, so neither the cutoff
# window nor Ki is the right lever (Ben: "(3) feels like going back to a
# problem we have solved"). Instead, a separate term: once a wheel is
# commanded but its encoder hasn't moved STALL_MIN_COUNTS for
# BOOST_DELAY_MS, add BOOST_STEP more PWM per tick in the commanded
# direction, so it reaches full power (MotorMax) about BOOST_RAMP_MS later
# - before STALL_CUTOFF_MS decides it's a real jam. Once the wheel moves
# the boost halves each tick rather than dropping at once, so a wheel that
# has just broken free isn't immediately dropped back onto the stone.
# Zero when the command is zero or changes direction. Reported as
# "BO <left> <right>" with MO. The DRV8871s' ~2 A current limit makes
# full power against a jam safe for the 1.5 s the cutoff allows.
BOOST_DELAY_MS = 300
BOOST_RAMP_MS = 1000
BOOST_DELAY_TICKS = BOOST_DELAY_MS // CTRL_LOOP_STEP_MS
BOOST_STEP = int(MotorMax * CTRL_LOOP_STEP_MS / BOOST_RAMP_MS)   # 25 per 100 ms tick

LM_boost, RM_boost = 0, 0
LM_boost_ticks, RM_boost_ticks = 0, 0
LM_boost_anchor, RM_boost_anchor = 0, 0


def _boost(setvel, position, anchor, ticks, boost):
    """One control tick of one side's breakaway boost -> (boost, ticks, anchor).
    boost carries the sign of the command."""
    if setvel == 0 or (boost != 0 and (boost > 0) != (setvel > 0)):
        return 0, 0, position
    if abs(position - anchor) >= STALL_MIN_COUNTS:
        return int(boost / 2), 0, position                 # moving: let go gradually
    ticks += 1
    if ticks > BOOST_DELAY_TICKS:
        step = BOOST_STEP if setvel > 0 else -BOOST_STEP
        boost = int(clamp(boost + step, -MotorMax, MotorMax))
    return boost, ticks, anchor


def boost_step():
    global LM_boost, RM_boost, LM_boost_ticks, RM_boost_ticks, LM_boost_anchor, RM_boost_anchor
    LM_boost, LM_boost_ticks, LM_boost_anchor = _boost(LM_setvel, LM_position, LM_boost_anchor, LM_boost_ticks, LM_boost)
    RM_boost, RM_boost_ticks, RM_boost_anchor = _boost(RM_setvel, RM_position, RM_boost_anchor, RM_boost_ticks, RM_boost)


def boost_reset():
    global LM_boost, RM_boost, LM_boost_ticks, RM_boost_ticks, LM_boost_anchor, RM_boost_anchor
    LM_boost, RM_boost, LM_boost_ticks, RM_boost_ticks = 0, 0, 0, 0
    LM_boost_anchor, RM_boost_anchor = LM_position, RM_position


def stall_clear():
    global LM_stall_ticks, RM_stall_ticks, LM_stall_anchor, RM_stall_anchor
    global LM_stall_fault, RM_stall_fault
    was_set = LM_stall_fault or RM_stall_fault
    LM_stall_ticks, RM_stall_ticks = 0, 0
    LM_stall_anchor, RM_stall_anchor = LM_position, RM_position
    LM_stall_fault, RM_stall_fault = 0, 0
    boost_reset()       # every stop comes through here: a boost left from before must not kick the next start
    if was_set:
        send_int("SF", 0, 0)


def motors_off():
    """Coast both motors and drop the speed loop's state, so the next
    start ramps up from zero rather than from a wound-up integral."""
    global LM_target_setvel, RM_target_setvel, LM_setvel, RM_setvel
    global integralLM, integralRM, ctrlEnabled, outLM, outRM
    LM_target_setvel, RM_target_setvel = 0.0, 0.0
    LM_setvel, RM_setvel = 0.0, 0.0
    integralLM, integralRM = 0.0, 0.0
    outLM, outRM = 0, 0
    ctrlEnabled = 0
    boost_reset()
    lm_set_motor_speed(0)
    rm_set_motor_speed(0)


def send_float(field, v1, v2):
    print("%s %d %d" % (field, int(v1 * 100.0), int(v2 * 100.0)))


def send_int(field, v1, v2):
    print("%s %d %d" % (field, v1, v2))


def send_long(field, v1, v2):
    print("%s %d %d" % (field, v1, v2))


def send_ultrasonic(sensor):
    pin_num = ULTRASONIC_PINS[sensor]
    trig_pin = Pin(pin_num, Pin.OUT)
    trig_pin.value(0)
    time.sleep_us(2)
    trig_pin.value(1)
    time.sleep_us(10)
    trig_pin.value(0)

    echo_pin = Pin(pin_num, Pin.IN)
    duration_us = time_pulse_us(echo_pin, 1, 13000)  # timeout ~2m, matches Arduino

    if duration_us < 0:
        d = -1
    else:
        d = (duration_us * 343) // 2000  # mm, two-way
        if d > 2000 or d == 0:
            d = -1

    print("U%d %d" % (sensor, d))


def user_command(cmd):
    """Parse one command line (see drive/protocol.py's encode_* for the
    wire format this must accept)."""
    global LM_target_setvel, RM_target_setvel, ctrlEnabled, TimeSpeedLastCommand
    global wp_state, TimePumpLastCommand
    global LM_Kp, RM_Kp, LM_Ki, RM_Ki, LM_Kd, RM_Kd, LM_Kf, RM_Kf, LM_Ka, RM_Ka
    global LM_Kb, RM_Kb, LM_Db, RM_Db, LM_Mi, RM_Mi, LM_Mj, RM_Mj, LM_Id, RM_Id
    global LM_Am, RM_Am, pwr_off_at_ms

    now = time.ticks_ms()
    parts = cmd.split()
    if not parts:
        return
    tag = parts[0]

    try:
        if tag == "SV" and len(parts) == 3:
            l1, l2 = int(parts[1]), int(parts[2])
            TimeSpeedLastCommand = now
            if l1 == 0 and l2 == 0:
                stall_clear()
            elif LM_stall_fault or RM_stall_fault:
                return  # latched stall cutoff - see stall_check(); only a stop clears it
            LM_target_setvel = float(clamp(l1, -200, 200))
            RM_target_setvel = float(clamp(l2, -200, 200))
            if l1 == 0 and l2 == 0:
                ctrlEnabled = 0
                LM_target_setvel = 0.0
                RM_target_setvel = 0.0
                lm_set_motor_speed(0)
                rm_set_motor_speed(0)
            elif ctrlEnabled == 0:
                ctrlEnabled = 1

        elif tag == "WP" and len(parts) == 2:
            wp_state = 1 if int(parts[1]) else 0
            pump1_en.value(wp_state)
            TimePumpLastCommand = now

        elif tag == "Kp" and len(parts) == 3:
            LM_Kp, RM_Kp = int(parts[1]) * 0.01, int(parts[2]) * 0.01
        elif tag == "Ki" and len(parts) == 3:
            LM_Ki, RM_Ki = int(parts[1]) * 0.01, int(parts[2]) * 0.01
        elif tag == "Kd" and len(parts) == 3:
            LM_Kd, RM_Kd = int(parts[1]) * 0.01, int(parts[2]) * 0.01
        elif tag == "Kf" and len(parts) == 3:
            LM_Kf, RM_Kf = int(parts[1]) * 0.01, int(parts[2]) * 0.01
        elif tag == "Ka" and len(parts) == 3:
            LM_Ka, RM_Ka = int(parts[1]) * 0.01, int(parts[2]) * 0.01
        elif tag == "Kb" and len(parts) == 3:
            LM_Kb, RM_Kb = int(parts[1]) * 0.01, int(parts[2]) * 0.01
        elif tag == "Db" and len(parts) == 3:
            LM_Db, RM_Db = int(parts[1]), int(parts[2])
        elif tag == "Mi" and len(parts) == 3:
            LM_Mi, RM_Mi = float(parts[1]), float(parts[2])
        elif tag == "Mj" and len(parts) == 3:
            LM_Mj, RM_Mj = float(parts[1]), float(parts[2])
        elif tag == "Id" and len(parts) == 3:
            LM_Id, RM_Id = int(parts[1]) * 0.01, int(parts[2]) * 0.01
        elif tag == "Am" and len(parts) == 3:
            LM_Am, RM_Am = float(parts[1]) * dt, float(parts[2]) * dt
        elif tag == "P_OFF" and len(parts) == 2:
            # Arms (or re-arms, on a later command) a delayed hard power
            # cut via pwr_en - see main()'s own check. Deliberately not
            # cancellable by design yet (no "call it off" command) - the
            # Pi is expected to be mid-clean-shutdown by the time it
            # sends this, so there's currently no case where it would
            # need to change its mind.
            pwr_off_at_ms = time.ticks_add(now, int(parts[1]) * 1000)
            power_log("P_OFF armed delay_s=%s" % parts[1])
    except ValueError:
        pass  # malformed command - ignore, same as the Arduino's sscanf failing silently


def control_step():
    global LM_setvel, RM_setvel, prevLM_pos, prevRM_pos
    global filtLM_vel, filtRM_vel, errLM, errRM, integralLM, integralRM
    global filtLM_dErr, filtRM_dErr, prev_errLM, prev_errRM
    global outLM, outRM, ctrlEnabled

    dLM = clamp(LM_target_setvel - LM_setvel, -LM_Am, LM_Am)
    dRM = clamp(RM_target_setvel - RM_setvel, -RM_Am, RM_Am)
    LM_setvel += dLM
    RM_setvel += dRM

    rawLM_vel = (LM_position - prevLM_pos) * cf
    rawRM_vel = (RM_position - prevRM_pos) * cf
    prevLM_pos = LM_position
    prevRM_pos = RM_position

    filtLM_vel = LM_Kb * filtLM_vel + (1.0 - LM_Kb) * rawLM_vel
    filtRM_vel = RM_Kb * filtRM_vel + (1.0 - RM_Kb) * rawRM_vel

    errLM = LM_setvel - filtLM_vel
    errRM = RM_setvel - filtRM_vel

    integralLM *= LM_Id
    integralRM *= RM_Id
    integralLM = clamp(integralLM + errLM * dt, LM_Mj, LM_Mi)
    integralRM = clamp(integralRM + errRM * dt, RM_Mj, RM_Mi)

    dErrLM = (errLM - prev_errLM) * cf
    dErrRM = (errRM - prev_errRM) * cf
    filtLM_dErr = filtLM_dErr * LM_Ka + (1.0 - LM_Ka) * dErrLM
    filtRM_dErr = filtRM_dErr * RM_Ka + (1.0 - RM_Ka) * dErrRM
    prev_errLM = errLM
    prev_errRM = errRM

    if ctrlEnabled > 0:
        boost_step()
    outLMf = LM_Kf * LM_setvel + LM_Kp * errLM + LM_Ki * integralLM + LM_Kd * filtLM_dErr + LM_boost
    outRMf = RM_Kf * RM_setvel + RM_Kp * errRM + RM_Ki * integralRM + RM_Kd * filtRM_dErr + RM_boost
    outLM = int(clamp(outLMf, -MotorMax, MotorMax))
    outRM = int(clamp(outRMf, -MotorMax, MotorMax))

    if ctrlEnabled > 0:
        # ctrlEnabled ramps 1->4 at start to avoid glitches
        outLM = ctrlEnabled * outLM // 4
        outRM = ctrlEnabled * outRM // 4
        ctrlEnabled = 4 if ctrlEnabled >= 4 else ctrlEnabled + 1
        applied_lm = lm_set_motor_speed(outLM)
        applied_rm = rm_set_motor_speed(outRM)
        stall_check(applied_lm, applied_rm)
    else:
        integralLM *= 0.3
        integralRM *= 0.3


outLM, outRM = 0, 0
errLM, errRM = 0.0, 0.0


def send_telemetry():
    global whichUpdate, whichControlUpdate

    if whichUpdate == 1:
        send_long("EN", LM_position, RM_position)
    elif whichUpdate == 2:
        send_float("SV", LM_setvel, RM_setvel)
    elif whichUpdate == 3:
        send_float("FV", filtLM_vel, filtRM_vel)
    elif whichUpdate == 4:
        send_float("ER", errLM, errRM)
    elif whichUpdate == 5:
        send_float("EI", integralLM, integralRM)
    elif whichUpdate == 6:
        send_float("ED", filtLM_dErr, filtRM_dErr)
    elif whichUpdate == 7:
        send_int("MO", outLM, outRM)
        send_int("BO", LM_boost, RM_boost)
    elif whichUpdate == 8:
        print("WP %d" % wp_state)
    elif whichUpdate == 9:
        print("GO %d" % ctrlEnabled)
        if LM_stall_fault or RM_stall_fault:
            send_int("SF", LM_stall_fault, RM_stall_fault)
    elif whichUpdate in (10, 11, 12, 13, 14):
        send_ultrasonic(whichUpdate - 10)
    elif whichUpdate == 15:
        if whichControlUpdate == 1:
            send_float("Kp", LM_Kp, RM_Kp)
        elif whichControlUpdate == 2:
            send_float("Ki", LM_Ki, RM_Ki)
        elif whichControlUpdate == 3:
            send_float("Kd", LM_Kd, RM_Kd)
        elif whichControlUpdate == 4:
            send_float("Kf", LM_Kf, RM_Kf)
        elif whichControlUpdate == 5:
            send_float("Ka", LM_Ka, RM_Ka)
        elif whichControlUpdate == 6:
            send_float("Kb", LM_Kb, RM_Kb)
        elif whichControlUpdate == 7:
            send_int("Db", LM_Db, RM_Db)
        elif whichControlUpdate == 8:
            send_int("Mi", int(LM_Mi), int(RM_Mi))
        elif whichControlUpdate == 9:
            send_int("Mj", int(LM_Mj), int(RM_Mj))
        elif whichControlUpdate == 10:
            send_float("Id", LM_Id, RM_Id)
        elif whichControlUpdate == 11:
            send_int("Am", int(LM_Am * cf), int(RM_Am * cf))
        elif whichControlUpdate == 12:
            print("Version %s" % VERSION)
        elif whichControlUpdate == 13:
            # Single value, not a L/R pair (like Version above) - see
            # drive/protocol.py's parse_line. Scaled x100 same as the
            # SCALED_TUNING_PARAMS convention, so "BV 1325" is 13.25V.
            print("BV %d" % int(pins.read_vbatt(vbatt_adc) * 100))
        whichControlUpdate = 0 if whichControlUpdate >= 13 else whichControlUpdate
        whichControlUpdate += 1

    whichUpdate = 0 if whichUpdate >= 15 else whichUpdate
    whichUpdate += 1


def main():
    global TimeSpeedLastCommand, TimePumpLastCommand, ctrlEnabled, wp_state, pwr_cut_logged
    global LM_target_setvel, RM_target_setvel

    poll = select.poll()
    poll.register(sys.stdin, select.POLLIN)
    rx_cmd = ""

    last_ctrl_time = time.ticks_ms()
    last_update_time = time.ticks_ms()
    TimeSpeedLastCommand = last_ctrl_time
    TimePumpLastCommand = last_ctrl_time

    while True:
        now = time.ticks_ms()

        if pwr_off_at_ms is not None and time.ticks_diff(now, pwr_off_at_ms) >= 0:
            pwr_en.value(0)  # cut the 12V rail - see gr6_pins.py's PWR_12V_EN comment
            if not pwr_cut_logged:
                pwr_cut_logged = True
                power_log("cut: GPIO6 low")

        while poll.poll(0):
            ch = sys.stdin.read(1)
            if ch == "\n":
                user_command(rx_cmd)
                rx_cmd = ""
            elif len(rx_cmd) < 80:
                rx_cmd += ch

        if time.ticks_diff(now, TimeSpeedLastCommand) > SV_TIMEOUT_MS:
            LM_target_setvel = 0.0
            RM_target_setvel = 0.0
            lm_set_motor_speed(0)
            rm_set_motor_speed(0)
            ctrlEnabled = 0
            stall_clear()
            TimeSpeedLastCommand = now

        if time.ticks_diff(now, TimePumpLastCommand) > PUMP_TIMEOUT_MS:
            wp_state = 0
            pump1_en.value(0)
            TimePumpLastCommand = now

        time_since_last_ctrl = time.ticks_diff(now, last_ctrl_time)
        if time_since_last_ctrl >= CTRL_LOOP_STEP_MS:
            last_ctrl_time = time.ticks_add(last_ctrl_time, CTRL_LOOP_STEP_MS)
            control_step()
        elif time.ticks_diff(now, last_update_time) >= 10 and time_since_last_ctrl < CTRL_LOOP_STEP_MS - 20:
            last_update_time = time.ticks_add(last_update_time, 10)
            send_telemetry()


try:
    main()
except BaseException as e:  # incl. KeyboardInterrupt from mpremote - logged, then re-raised
    power_log("main() stopped: %r" % (e,))
    raise
