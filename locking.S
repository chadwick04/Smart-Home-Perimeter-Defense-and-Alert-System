; ==============================================================================
; Project: Smart Home Perimeter Defense and Alert System (AND Logic + 360 Servo)
; Microcontroller: ATmega328P (Arduino Nano)
; Clock Speed: 16 MHz
; Language: AVR Assembly (.S format)
; Ultrasonic Window (Prescaler 64 -> 4us/tick):
;   - < 3 cm (~44 ticks): Ignored (ALARM_OFF)
;   - 5 cm to 7 cm (~73 to 102 ticks): Triggered (ALARM_ON when IR also detects)
;   - >= 8 cm (~117 ticks): Ignored (ALARM_OFF)
; 360 Servo PWM (PB1 / D9):
;   - STOP (Neutral, 1.5ms):  375 ticks (0x0177)
;   - SPIN OPEN (CCW, 1.0ms): 250 ticks (0x00FA) for ~500ms, then STOP
;   - SPIN CLOSE (CW, 2.0ms): 500 ticks (0x01F4) for ~500ms, then STOP
; Inputs:  PD5 (Master Button), PD6 (Safety Button),
;          PD2 (HW-006 IR), PD4 (HC-SR04 Echo)
; Outputs: PD3 (HC-SR04 Trig), PD7 (Test LED / Relay),
;          PB0 (Buzzer), PB1 (Servo PWM),
;          PB2 (Master Button Indicator LED), PB3 (Safety Button Indicator LED)
; ==============================================================================

#define __SFR_OFFSET 0
#include <avr/io.h>

.global setup
.global loop

setup:
; Initialize Stack Pointer
ldi r16, lo8(RAMEND)
out SPL, r16
ldi r16, hi8(RAMEND)
out SPH, r16

; Port D Directions: PD3 & PD7 Output, PD2, PD4, PD5, PD6 Input
ldi r16, (1 << 3) | (1 << 7)
out DDRD, r16

; Enable Internal Pull-ups on PD5 (Master Button) & PD6 (Safety Button)
ldi r16, (1 << 5) | (1 << 6)
out PORTD, r16

; Port B Directions: PB0 (Buzzer), PB1 (Servo PWM), PB2 (Master LED), PB3 (Safety LED) Output
sbi DDRB, 0
sbi DDRB, 1
sbi DDRB, 2
sbi DDRB, 3

; Configure Timer1 Fast PWM Mode 14 (50Hz Servo Control)
; Prescaler 64 -> 250kHz timer clock (4us per tick)
ldi r16, (1 << COM1A1) | (1 << WGM11)
sts TCCR1A, r16
ldi r16, (1 << WGM13) | (1 << WGM12) | (1 << CS11) | (1 << CS10)
sts TCCR1B, r16

; Set TOP value for 50Hz (20ms / 4us - 1 = 4999 = 0x1387)
ldi r16, 0x13
sts ICR1H, r16
ldi r16, 0x87
sts ICR1L, r16

; Default 360 Servo State: STOPPED (1.5ms = 375 ticks = 0x0177)
ldi r16, 0x01
sts OCR1AH, r16
ldi r16, 0x77
sts OCR1AL, r16

; r23 tracks logical lock state: 0 = Open, 1 = Closed/Locked (starts locked)
ldi r23, 1

; Toggle states in r20: bit 0 = Master ON/OFF, bit 1 = Safety ON/OFF
clr r20

; Previous button states in r21: start unpressed (HIGH = 1)
ldi r21, (1 << 5) | (1 << 6)

ret


; ~20ms Debounce Delay at 16MHz
DEBOUNCE_DELAY:
ldi r24, 0x80
DEB_OUTER:
ldi r25, 0xFF
DEB_INNER:
dec r25
brne DEB_INNER
dec r24
brne DEB_OUTER
ret


; ~50ms Loop Settle Delay at 16MHz
LOOP_SETTLE_DELAY:
ldi r24, 0xFF
SET_OUTER:
ldi r25, 0xC8
SET_INNER:
dec r25
brne SET_INNER
dec r24
brne SET_OUTER
ret


; ~500ms Servo Turn Delay at 16MHz (Adjust r26 to tune exact rotation angle)
SERVO_TURN_DELAY:
ldi r26, 10                 ; 10 x ~50ms = ~500ms
TURN_LOOP:
rcall LOOP_SETTLE_DELAY
dec r26
brne TURN_LOOP
ret


; Stop 360 Servo (Neutral 1.5ms = 0x0177)
SET_SERVO_STOP:
ldi r16, 0x01
sts OCR1AH, r16
ldi r16, 0x77
sts OCR1AL, r16
ret


; Spin 360 Servo to OPEN (1.0ms = 0x00FA for ~500ms), then STOP
SET_SERVO_OPEN:
tst r23                     ; Already open (r23 == 0)?
breq SERVO_OPEN_DONE
ldi r16, 0x00
sts OCR1AH, r16
ldi r16, 0xFA
sts OCR1AL, r16
rcall SERVO_TURN_DELAY      ; Spin for ~500ms
rcall SET_SERVO_STOP        ; Stop servo
clr r23                     ; Mark state as Open (0)
SERVO_OPEN_DONE:
ret


; Spin 360 Servo to CLOSE/LOCK (2.0ms = 0x01F4 for ~500ms), then STOP
SET_SERVO_CLOSE:
cpi r23, 1                  ; Already closed (r23 == 1)?
breq SERVO_CLOSE_DONE
ldi r16, 0x01
sts OCR1AH, r16
ldi r16, 0xF4
sts OCR1AL, r16
rcall SERVO_TURN_DELAY      ; Spin for ~500ms
rcall SET_SERVO_STOP        ; Stop servo
ldi r23, 1                  ; Mark state as Closed/Locked (1)
SERVO_CLOSE_DONE:
ret


loop:
MAIN_LOOP:
in r16, PIND

; --- 1. MASTER BUTTON (PD5, Active LOW) Toggle on Press ---
sbrs r21, 5                 ; Was HIGH previously?
rjmp UPDATE_PREV_PD5        ; Already LOW, wait until released
sbrc r16, 5                 ; Is LOW now (pressed)?
rjmp UPDATE_PREV_PD5        ; Still HIGH (not pressed)

rcall DEBOUNCE_DELAY
in r16, PIND
sbrc r16, 5                 ; Confirm still pressed after debounce
rjmp UPDATE_PREV_PD5

ldi r22, (1 << 0)
eor r20, r22                ; Toggle Master state (bit 0 of r20)

WAIT_RELEASE_PD5:
in r16, PIND
sbrs r16, 5                 ; Wait until PD5 returns HIGH (released)
rjmp WAIT_RELEASE_PD5
rcall DEBOUNCE_DELAY

UPDATE_PREV_PD5:
in r16, PIND
bst r16, 5
bld r21, 5


; --- 2. SAFETY BUTTON (PD6, Active LOW) Toggle on Press ---
sbrs r21, 6                 ; Was HIGH previously?
rjmp UPDATE_PREV_PD6        ; Already LOW, wait until released
sbrc r16, 6                 ; Is LOW now (pressed)?
rjmp UPDATE_PREV_PD6        ; Still HIGH (not pressed)

rcall DEBOUNCE_DELAY
in r16, PIND
sbrc r16, 6                 ; Confirm still pressed after debounce
rjmp UPDATE_PREV_PD6

ldi r22, (1 << 1)
eor r20, r22                ; Toggle Safety state (bit 1 of r20)

WAIT_RELEASE_PD6:
in r16, PIND
sbrs r16, 6                 ; Wait until PD6 returns HIGH (released)
rjmp WAIT_RELEASE_PD6
rcall DEBOUNCE_DELAY

UPDATE_PREV_PD6:
in r16, PIND
bst r16, 6
bld r21, 6


; --- 3. SAFETY INDICATOR LED (PB3 / D11) ---
sbrc r20, 1
rjmp SAFETY_LED_ON
cbi PORTB, 3
rjmp CHECK_MASTER_STATE

SAFETY_LED_ON:
sbi PORTB, 3


CHECK_MASTER_STATE:
; --- 4. MASTER STATE CHECK (r20 bit 0) ---
sbrc r20, 0
rjmp MASTER_IS_ON
rjmp SYSTEM_OFF

MASTER_IS_ON:
sbi PORTB, 2                ; Master Indicator LED (PB2 / D10) ON

; --- 5. CHECK IR SENSOR (PD2) - Must be HIGH to proceed ---
sbrs r16, 2
rjmp ALARM_OFF              ; IR did not detect -> Alarm OFF immediately (AND logic)

; --- 6. CHECK ULTRASONIC SENSOR (PD3/PD4) - Trigger only at 5-7 cm ---
CHECK_ULTRASONIC:
; Trigger Ultrasonic Pulse (PD3 HIGH for ~10us)
sbi PORTD, 3
ldi r16, 40

D10US:
dec r16
brne D10US
cbi PORTD, 3

; Wait Echo HIGH (PD4) with 16-bit timeout (~25ms)
ldi r17, 0xFA
WAIT_HI_OUTER:
ldi r18, 0xFF

WAIT_HI_INNER:
in r16, PIND
sbrc r16, 4
rjmp ECHO_RECEIVED

dec r18
brne WAIT_HI_INNER
dec r17
brne WAIT_HI_OUTER
rjmp ALARM_OFF              ; Timeout: no echo -> Open

ECHO_RECEIVED:
; Measure Echo HIGH pulse width with Timer0 (Prescaler 64 -> 4us/tick)
clr r16
out TCNT0, r16
ldi r16, (1 << CS01) | (1 << CS00)
out TCCR0B, r16

WAIT_LO:
in r16, PIND
sbrc r16, 4
rjmp WAIT_LO

in r19, TCNT0
clr r16
out TCCR0B, r16             ; Stop Timer0

; Ignore closer than 3 cm (~44 ticks)
cpi r19, 44
brlo ALARM_OFF

; Ignore 8 cm or farther (~117 ticks)
cpi r19, 117
brsh ALARM_OFF

; Require at least 5 cm (~73 ticks) and up to 7 cm (~102 ticks)
cpi r19, 73
brlo ALARM_OFF

cpi r19, 103
brsh ALARM_OFF

rjmp ALARM_ON               ; BOTH IR and Ultrasonic (5-7 cm) detected -> Lock & Alarm ON


ALARM_OFF:
cbi PORTB, 0                ; Buzzer OFF
cbi PORTD, 7                ; Test LED / Relay OFF
rcall SET_SERVO_OPEN        ; Spin to open once if not already open
rjmp LOOP_END

ALARM_ON:
sbi PORTB, 0                ; Buzzer ON
rcall SET_SERVO_CLOSE       ; Spin to close once if not already closed

; Test LED / Relay (PD7) follows latched Safety state (r20 bit 1)
sbrc r20, 1
rjmp RELAY_LED_ON
cbi PORTD, 7
rjmp LOOP_END

RELAY_LED_ON:
sbi PORTD, 7
rjmp LOOP_END


SYSTEM_OFF:
cbi PORTB, 2                ; Master Indicator LED (PB2 / D10) OFF
cbi PORTB, 0                ; Buzzer OFF
cbi PORTD, 7                ; Test LED / Relay OFF
rcall SET_SERVO_CLOSE       ; Spin to close once if not already closed

LOOP_END:
rcall LOOP_SETTLE_DELAY
rjmp MAIN_LOOP
;new