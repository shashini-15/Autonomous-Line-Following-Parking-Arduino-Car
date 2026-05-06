

.include "m328pdef.inc"




; Line IR sensors
.equ IR_LEFT_BIT    = 2        ; D2 / PD2
.equ IR_MIDDLE_BIT  = 3        ; D3 / PD3
.equ IR_RIGHT_BIT   = 4        ; D4 / PD4

; Parking IR sensor
.equ PARK_IR_BIT    = 0        ; A0 / PC0

.equ TRIG_BIT = 1        ; A1 / PC1
.equ ECHO_BIT = 2        ; A2 / PC2

; Motor driver TB6612FNG
.equ AIN2_BIT       = 0        ; D8  / PB0
.equ AIN1_BIT       = 1        ; D9  / PB1
.equ PWMA_BIT       = 2        ; D10 / PB2 / OC1B
.equ STBY_BIT       = 4        ; D12 / PB4

.equ PWMB_BIT       = 5        ; D5 / PD5 / OC0B
.equ BIN2_BIT       = 6        ; D6 / PD6
.equ BIN1_BIT       = 7        ; D7 / PD7

.equ OBSTACLE_DISTANCE = 15
.equ CLEAR_DISTANCE    = 20

; ============================================================
; SPEED VALUES - YOUR CALIBRATED VALUES
; ============================================================

.equ RIGHT_BASE      = 100
.equ LEFT_BASE       = 92

.equ SOFT_LEFT_R     = 105
.equ SOFT_LEFT_L     = 75

.equ HARD_LEFT_R     = 130
.equ HARD_LEFT_L     = 60

.equ SOFT_RIGHT_R    = 75
.equ SOFT_RIGHT_L    = 105

.equ HARD_RIGHT_R    = 60
.equ HARD_RIGHT_L    = 130


; ============================================================
; PARKING MODE SLOW SPEED VALUES
; ============================================================

.equ PARK_RIGHT_BASE    = 70
.equ PARK_LEFT_BASE     = 64

.equ PARK_SOFT_LEFT_R   = 75
.equ PARK_SOFT_LEFT_L   = 52

.equ PARK_HARD_LEFT_R   = 90
.equ PARK_HARD_LEFT_L   = 45

.equ PARK_SOFT_RIGHT_R  = 52
.equ PARK_SOFT_RIGHT_L  = 75

.equ PARK_HARD_RIGHT_R  = 45
.equ PARK_HARD_RIGHT_L  = 90


; ============================================================
; MARKER TIMING VALUES
; ============================================================

.equ MARK_WINDOW_MS_L       = low(420)
.equ MARK_WINDOW_MS_H       = high(420)

.equ MARK_COOLDOWN_MS_L     = low(300)
.equ MARK_COOLDOWN_MS_H     = high(300)

.equ DOUBLE_MARK_MIN_GAP_L  = low(120)
.equ DOUBLE_MARK_MIN_GAP_H  = high(120)

.equ DOUBLE_MARK_MAX_GAP_L  = low(1500)
.equ DOUBLE_MARK_MAX_GAP_H  = high(1500)


; ============================================================
; REVERSE PARKING VALUES
; Change only these if your parking angle needs tuning
; ============================================================

.equ PARK_STOP_TIME_L       = low(100)
.equ PARK_STOP_TIME_H       = high(100)

.equ REVERSE_STRAIGHT_R     = 80
.equ REVERSE_STRAIGHT_L     = 78
.equ REVERSE_STRAIGHT_MS_L  = low(100)
.equ REVERSE_STRAIGHT_MS_H  = high(100)

.equ REVERSE_RIGHT_R        = 25
.equ REVERSE_RIGHT_L        = 100
.equ REVERSE_RIGHT_MS_L     = low(950)
.equ REVERSE_RIGHT_MS_H     = high(950)

.equ FINAL_REVERSE_R        = 65
.equ FINAL_REVERSE_L        = 65
.equ FINAL_REVERSE_MS_L     = low(350)
.equ FINAL_REVERSE_MS_H     = high(350)

.equ PARK_COMPLETE_STOP_L   = low(1000)
.equ PARK_COMPLETE_STOP_H   = high(1000)


; ============================================================
; SRAM VARIABLES
; ============================================================

.dseg

ms_count_l:             .byte 1
ms_count_h:             .byte 1

lastTurn:               .byte 1      ; 0 = straight, 1 = right, 255 = left

parkingMode:            .byte 1      ; 0/1
parkingFinished:        .byte 1      ; 0/1

markWindowActive:       .byte 1      ; 0/1
markWindowStart_l:      .byte 1
markWindowStart_h:      .byte 1

seenMask:               .byte 1      ; bit0=L, bit1=M, bit2=R

lastMarkerTime_l:       .byte 1
lastMarkerTime_h:       .byte 1

parkingExitMarkCount:   .byte 1
firstExitMarkTime_l:    .byte 1
firstExitMarkTime_h:    .byte 1


; ============================================================
; CODE
; ============================================================

.cseg

.org 0x0000
    rjmp RESET

.org OC2Aaddr
    rjmp TIMER2_COMPA_ISR


; ============================================================
; RESET / SETUP
; ============================================================

RESET:
    ; Stack setup
    ldi r16, high(RAMEND)
    out SPH, r16
    ldi r16, low(RAMEND)
    out SPL, r16

    ; Clear SRAM variables
    ldi r16, 0
    sts ms_count_l, r16
    sts ms_count_h, r16
    sts lastTurn, r16
    sts parkingMode, r16
    sts parkingFinished, r16
    sts markWindowActive, r16
    sts markWindowStart_l, r16
    sts markWindowStart_h, r16
    sts seenMask, r16
    sts lastMarkerTime_l, r16
    sts lastMarkerTime_h, r16
    sts parkingExitMarkCount, r16
    sts firstExitMarkTime_l, r16
    sts firstExitMarkTime_h, r16

    ; --------------------------------------------------------
    ; GPIO setup
    ; --------------------------------------------------------

    ; PORTD:
    ; PD2, PD3, PD4 = inputs
    ; PD5, PD6, PD7 = outputs
    ldi r16, (1<<PWMB_BIT) | (1<<BIN2_BIT) | (1<<BIN1_BIT)
    out DDRD, r16

    ; No pullups on IR pins, same as Arduino INPUT
    ldi r16, 0
    out PORTD, r16

    ; PORTB:
    ; PB0, PB1, PB2, PB4 = outputs
    ldi r16, (1<<AIN2_BIT) | (1<<AIN1_BIT) | (1<<PWMA_BIT) | (1<<STBY_BIT)
    out DDRB, r16

    ; STBY HIGH
    ldi r16, (1<<STBY_BIT)
    out PORTB, r16

    ; PORTC:
    ; PC0 = parking IR input
; PC0 = parking IR input
; PC1 = ultrasonic TRIG output
; PC2 = ultrasonic ECHO input
ldi r16, (1<<TRIG_BIT)
out DDRC, r16

; TRIG low, no pullups
ldi r16, 0
out PORTC, r16


    ; --------------------------------------------------------
    ; Timer0 PWM for LEFT motor on D5 / OC0B
    ; Fast PWM 8-bit, non-inverting, prescaler 64
    ; --------------------------------------------------------
    ldi r16, (1<<COM0B1) | (1<<WGM01) | (1<<WGM00)
    out TCCR0A, r16

    ldi r16, (1<<CS01) | (1<<CS00)
    out TCCR0B, r16

    ldi r16, 0
    out OCR0B, r16


    ; --------------------------------------------------------
    ; Timer1 PWM for RIGHT motor on D10 / OC1B
    ; Fast PWM 8-bit, non-inverting, prescaler 64
    ; --------------------------------------------------------
    ldi r16, (1<<COM1B1) | (1<<WGM10)
    sts TCCR1A, r16

    ldi r16, (1<<WGM12) | (1<<CS11) | (1<<CS10)
    sts TCCR1B, r16

    ldi r16, 0
    sts OCR1BH, r16
    sts OCR1BL, r16


    ; --------------------------------------------------------
    ; Timer2 for 1 ms system tick
    ; CTC mode, prescaler 64
    ; 16 MHz / 64 = 250 kHz
    ; 250 counts = 1 ms
    ; OCR2A = 249
    ; --------------------------------------------------------
    ldi r16, (1<<WGM21)
    sts TCCR2A, r16

    ldi r16, 249
    sts OCR2A, r16

    ldi r16, (1<<OCIE2A)
    sts TIMSK2, r16

    ldi r16, (1<<CS22)
    sts TCCR2B, r16

    sei

    rcall STOP_MOTORS


; ============================================================
; MAIN LOOP
; ============================================================

MAIN_LOOP:

    ; If parking finished, stay stopped forever
    lds r16, parkingFinished
    tst r16
    breq MAIN_CONTINUE

PARKED_FOREVER:
    rcall STOP_MOTORS
    rjmp PARKED_FOREVER

MAIN_CONTINUE:

    ; Check obstacle before line following
    rcall OBSTACLE_DETECTED
    tst r16
    breq NO_OBSTACLE_NOW

    rcall STOP_MOTORS
    rcall WAIT_UNTIL_CLEAR

NO_OBSTACLE_NOW:

    ; Read line sensors into r20
    rcall READ_LINE_SENSORS

    ; Handle horizontal marker logic
    rcall HANDLE_MARKERS

    ; If parkingMode active, check parking IR immediately
    lds r16, parkingMode
    tst r16
    breq DO_LINE_FOLLOW

    rcall PARK_IR_DETECTED
    tst r16
    breq DO_LINE_FOLLOW

    ; Parking signal detected
    rcall DO_REVERSE_PARKING

    ldi r16, 1
    sts parkingFinished, r16

    ldi r16, 0
    sts parkingMode, r16

    rjmp MAIN_LOOP


DO_LINE_FOLLOW:
    rcall FOLLOW_LINE
    rjmp MAIN_LOOP


; ============================================================
; TIMER2 ISR - 1 ms tick
; ============================================================

TIMER2_COMPA_ISR:
    push r16
    in r16, SREG
    push r16
    push r17

    lds r16, ms_count_l
    lds r17, ms_count_h

    subi r16, low(-1)
    sbci r17, high(-1)

    sts ms_count_l, r16
    sts ms_count_h, r17

    pop r17
    pop r16
    out SREG, r16
    pop r16
    reti


; ============================================================
; READ CURRENT MILLIS
; Output:
;   r25:r24 = ms_count
; ============================================================

GET_MILLIS:
    cli
    lds r24, ms_count_l
    lds r25, ms_count_h
    sei
    ret


; ============================================================
; READ LINE SENSORS
; Output:
;   r20 bit0 = left
;   r20 bit1 = middle
;   r20 bit2 = right
; ============================================================

READ_LINE_SENSORS:
    in r16, PIND
    clr r20

    sbrc r16, IR_LEFT_BIT
    ori r20, 0b00000001

    sbrc r16, IR_MIDDLE_BIT
    ori r20, 0b00000010

    sbrc r16, IR_RIGHT_BIT
    ori r20, 0b00000100

    ret


; ============================================================
; PARKING IR DETECTION
; A0 / PC0
; LOW = detected
; Output:
;   r16 = 1 detected
;   r16 = 0 not detected
; ============================================================

PARK_IR_DETECTED:
    in r17, PINC

    ; if PC0 is clear, signal detected
    sbrs r17, PARK_IR_BIT
    rjmp PARK_IR_YES

    ldi r16, 0
    ret

PARK_IR_YES:
    ldi r16, 1
    ret


; ============================================================
; HANDLE HORIZONTAL MARKERS
; Uses r20 sensor mask
;
; Normal mode:
;   needs L + M + R within window
;
; Parking mode:
;   needs middle + one outer sensor
; ============================================================

HANDLE_MARKERS:
    push r20

    rcall GET_MILLIS
    ; current time now in r25:r24

    ; --------------------------------------------------------
    ; Cooldown check:
    ; if now - lastMarkerTime < 300, return
    ; --------------------------------------------------------
    lds r18, lastMarkerTime_l
    lds r19, lastMarkerTime_h

    mov r22, r24
    mov r23, r25
    sub r22, r18
    sbc r23, r19

    ldi r18, MARK_COOLDOWN_MS_L
    ldi r19, MARK_COOLDOWN_MS_H

    cp r22, r18
    cpc r23, r19
    brsh CONTINUE_AFTER_COOLDOWN
rjmp HANDLE_MARKERS_EXIT

CONTINUE_AFTER_COOLDOWN:


    ; --------------------------------------------------------
    ; If mark window not active and outer sensor seen, start window
    ; outerSeen = left or right
    ; --------------------------------------------------------
    lds r16, markWindowActive
    tst r16
    brne MARK_WINDOW_RUNNING

    pop r20
    push r20

    mov r16, r20
    andi r16, 0b00000101       ; left or right
    tst r16
    breq HANDLE_MARKERS_EXIT

    ; Start mark window
    ldi r16, 1
    sts markWindowActive, r16

    sts markWindowStart_l, r24
    sts markWindowStart_h, r25

    ldi r16, 0
    sts seenMask, r16


MARK_WINDOW_RUNNING:

    ; --------------------------------------------------------
    ; Update seenMask from current sensors
    ; --------------------------------------------------------
    lds r16, seenMask
    pop r20
    push r20
    or r16, r20
    andi r16, 0b00000111
    sts seenMask, r16

    ; r16 = seenMask
    ; Count/confirm marker
    lds r17, parkingMode
    tst r17
    brne PARKING_MODE_MARK_CHECK


NORMAL_MODE_MARK_CHECK:
    ; Need all 3 sensors seen: 0b111
    cpi r16, 0b00000111
    breq MARK_CONFIRMED
    rjmp CHECK_MARK_TIMEOUT


PARKING_MODE_MARK_CHECK:
    ; Need middle + at least one outer:
    ; middle bit = bit1
    ; outer bits = bit0 or bit2
    mov r18, r16
    andi r18, 0b00000010
    tst r18
    breq CHECK_MARK_TIMEOUT

    mov r18, r16
    andi r18, 0b00000101
    tst r18
    breq CHECK_MARK_TIMEOUT

    rjmp MARK_CONFIRMED


CHECK_MARK_TIMEOUT:
    ; if now - markWindowStart > 420, cancel window
    lds r18, markWindowStart_l
    lds r19, markWindowStart_h

    mov r22, r24
    mov r23, r25
    sub r22, r18
    sbc r23, r19

    ldi r18, MARK_WINDOW_MS_L
    ldi r19, MARK_WINDOW_MS_H

    cp r22, r18
    cpc r23, r19
    brlo HANDLE_MARKERS_EXIT

    ; timeout
    ldi r16, 0
    sts markWindowActive, r16
    rjmp HANDLE_MARKERS_EXIT


MARK_CONFIRMED:
    ; Save last marker time
    sts lastMarkerTime_l, r24
    sts lastMarkerTime_h, r25

    ; markWindowActive = false
    ldi r16, 0
    sts markWindowActive, r16

    ; Process marker event
    rcall PROCESS_MARKER_EVENT


HANDLE_MARKERS_EXIT:
    pop r20
    ret


; ============================================================
; PROCESS MARKER EVENT
;
; If not parking:
;   parkingMode = 1
;
; If parking:
;   count two marks and exit parking mode after second
; ============================================================

PROCESS_MARKER_EVENT:
    rcall GET_MILLIS
    ; now = r25:r24

    lds r16, parkingMode
    tst r16
    brne ALREADY_IN_PARKING

    ; parkingMode = true
    ldi r16, 1
    sts parkingMode, r16

    ; reset exit marker count
    ldi r16, 0
    sts parkingExitMarkCount, r16
    sts firstExitMarkTime_l, r16
    sts firstExitMarkTime_h, r16

    ret


ALREADY_IN_PARKING:
    lds r16, parkingExitMarkCount
    tst r16
    brne EXIT_MARK_SECOND_CHECK

    ; First exit mark
    ldi r16, 1
    sts parkingExitMarkCount, r16

    sts firstExitMarkTime_l, r24
    sts firstExitMarkTime_h, r25

    ret


EXIT_MARK_SECOND_CHECK:
    ; gap = now - firstExitMarkTime
    lds r18, firstExitMarkTime_l
    lds r19, firstExitMarkTime_h

    mov r22, r24
    mov r23, r25
    sub r22, r18
    sbc r23, r19

    ; if gap < 120, ignore/restart as first
    ldi r18, DOUBLE_MARK_MIN_GAP_L
    ldi r19, DOUBLE_MARK_MIN_GAP_H

    cp r22, r18
    cpc r23, r19
    brlo RESTART_EXIT_MARK_COUNT

    ; if gap > 1500, restart
    ldi r18, DOUBLE_MARK_MAX_GAP_L
    ldi r19, DOUBLE_MARK_MAX_GAP_H

    cp r22, r18
    cpc r23, r19
    brlo VALID_SECOND_EXIT_MARK
    breq VALID_SECOND_EXIT_MARK

    rjmp RESTART_EXIT_MARK_COUNT


VALID_SECOND_EXIT_MARK:
    ; parkingMode = false
    ldi r16, 0
    sts parkingMode, r16
    sts parkingExitMarkCount, r16
    sts firstExitMarkTime_l, r16
    sts firstExitMarkTime_h, r16
    ret


RESTART_EXIT_MARK_COUNT:
    ldi r16, 1
    sts parkingExitMarkCount, r16

    sts firstExitMarkTime_l, r24
    sts firstExitMarkTime_h, r25
    ret


; ============================================================
; LINE FOLLOWING
; r20 sensor mask:
;   0b010 = center
;   0b011 = soft left
;   0b110 = soft right
;   0b001 = hard left
;   0b100 = hard right
;   0b000 = lost line
; ============================================================

FOLLOW_LINE:
    ; Check parking mode
    lds r16, parkingMode
    tst r16

    breq FOLLOW_LINE_NORMAL
    rjmp FOLLOW_LINE_PARKING


FOLLOW_LINE_NORMAL:
    cpi r20, 0b00000010
    breq NORMAL_CENTER

    cpi r20, 0b00000011
    breq NORMAL_SOFT_LEFT

    cpi r20, 0b00000110
    breq NORMAL_SOFT_RIGHT

    cpi r20, 0b00000001
    breq NORMAL_HARD_LEFT

    cpi r20, 0b00000100
    breq NORMAL_HARD_RIGHT

    cpi r20, 0b00000000
    breq NORMAL_LOST

    ; unknown / all black
    ldi r24, RIGHT_BASE
    ldi r22, LEFT_BASE
    rcall MOVE_FORWARD
    ret


NORMAL_CENTER:
    ldi r24, RIGHT_BASE
    ldi r22, LEFT_BASE
    rcall MOVE_FORWARD
    ldi r16, 0
    sts lastTurn, r16
    ret

NORMAL_SOFT_LEFT:
    ldi r24, SOFT_LEFT_R
    ldi r22, SOFT_LEFT_L
    rcall MOVE_FORWARD
    ldi r16, 255
    sts lastTurn, r16
    ret

NORMAL_SOFT_RIGHT:
    ldi r24, SOFT_RIGHT_R
    ldi r22, SOFT_RIGHT_L
    rcall MOVE_FORWARD
    ldi r16, 1
    sts lastTurn, r16
    ret

NORMAL_HARD_LEFT:
    ldi r24, HARD_LEFT_R
    ldi r22, HARD_LEFT_L
    rcall MOVE_FORWARD
    ldi r16, 255
    sts lastTurn, r16
    ret

NORMAL_HARD_RIGHT:
    ldi r24, HARD_RIGHT_R
    ldi r22, HARD_RIGHT_L
    rcall MOVE_FORWARD
    ldi r16, 1
    sts lastTurn, r16
    ret

NORMAL_LOST:
    lds r16, lastTurn
    cpi r16, 255
    breq NORMAL_LOST_LEFT
    cpi r16, 1
    breq NORMAL_LOST_RIGHT

    ldi r24, RIGHT_BASE
    ldi r22, LEFT_BASE
    rcall MOVE_FORWARD
    ret

NORMAL_LOST_LEFT:
    ldi r24, HARD_LEFT_R
    ldi r22, HARD_LEFT_L
    rcall MOVE_FORWARD
    ret

NORMAL_LOST_RIGHT:
    ldi r24, HARD_RIGHT_R
    ldi r22, HARD_RIGHT_L
    rcall MOVE_FORWARD
    ret


FOLLOW_LINE_PARKING:
    cpi r20, 0b00000010
    breq PARK_CENTER

    cpi r20, 0b00000011
    breq PARK_SOFT_LEFT

    cpi r20, 0b00000110
    breq PARK_SOFT_RIGHT

    cpi r20, 0b00000001
    breq PARK_HARD_LEFT

    cpi r20, 0b00000100
    breq PARK_HARD_RIGHT

    cpi r20, 0b00000000
    breq PARK_LOST

    ; unknown / all black
    ldi r24, PARK_RIGHT_BASE
    ldi r22, PARK_LEFT_BASE
    rcall MOVE_FORWARD
    ret


PARK_CENTER:
    ldi r24, PARK_RIGHT_BASE
    ldi r22, PARK_LEFT_BASE
    rcall MOVE_FORWARD
    ldi r16, 0
    sts lastTurn, r16
    ret

PARK_SOFT_LEFT:
    ldi r24, PARK_SOFT_LEFT_R
    ldi r22, PARK_SOFT_LEFT_L
    rcall MOVE_FORWARD
    ldi r16, 255
    sts lastTurn, r16
    ret

PARK_SOFT_RIGHT:
    ldi r24, PARK_SOFT_RIGHT_R
    ldi r22, PARK_SOFT_RIGHT_L
    rcall MOVE_FORWARD
    ldi r16, 1
    sts lastTurn, r16
    ret

PARK_HARD_LEFT:
    ldi r24, PARK_HARD_LEFT_R
    ldi r22, PARK_HARD_LEFT_L
    rcall MOVE_FORWARD
    ldi r16, 255
    sts lastTurn, r16
    ret

PARK_HARD_RIGHT:
    ldi r24, PARK_HARD_RIGHT_R
    ldi r22, PARK_HARD_RIGHT_L
    rcall MOVE_FORWARD
    ldi r16, 1
    sts lastTurn, r16
    ret

PARK_LOST:
    lds r16, lastTurn
    cpi r16, 255
    breq PARK_LOST_LEFT
    cpi r16, 1
    breq PARK_LOST_RIGHT

    ldi r24, PARK_RIGHT_BASE
    ldi r22, PARK_LEFT_BASE
    rcall MOVE_FORWARD
    ret

PARK_LOST_LEFT:
    ldi r24, PARK_HARD_LEFT_R
    ldi r22, PARK_HARD_LEFT_L
    rcall MOVE_FORWARD
    ret

PARK_LOST_RIGHT:
    ldi r24, PARK_HARD_RIGHT_R
    ldi r22, PARK_HARD_RIGHT_L
    rcall MOVE_FORWARD
    ret


; ============================================================
; REVERSE PARKING SEQUENCE
; ============================================================

DO_REVERSE_PARKING:
    rcall STOP_MOTORS

    ldi r24, PARK_STOP_TIME_L
    ldi r25, PARK_STOP_TIME_H
    rcall DELAY_MS

    ; reverse straight
    ldi r24, REVERSE_STRAIGHT_R
    ldi r22, REVERSE_STRAIGHT_L
    rcall MOVE_REVERSE

    ldi r24, REVERSE_STRAIGHT_MS_L
    ldi r25, REVERSE_STRAIGHT_MS_H
    rcall DELAY_MS

    ; reverse into right slot
    ldi r24, REVERSE_RIGHT_R
    ldi r22, REVERSE_RIGHT_L
    rcall MOVE_REVERSE

    ldi r24, REVERSE_RIGHT_MS_L
    ldi r25, REVERSE_RIGHT_MS_H
    rcall DELAY_MS

    ; final reverse
    ldi r24, FINAL_REVERSE_R
    ldi r22, FINAL_REVERSE_L
    rcall MOVE_REVERSE

    ldi r24, FINAL_REVERSE_MS_L
    ldi r25, FINAL_REVERSE_MS_H
    rcall DELAY_MS

    rcall STOP_MOTORS

    ldi r24, PARK_COMPLETE_STOP_L
    ldi r25, PARK_COMPLETE_STOP_H
    rcall DELAY_MS

    ret


; ============================================================
; MOTOR CONTROL
;
; Input:
;   r24 = right speed
;   r22 = left speed
; ============================================================

MOVE_FORWARD:
    ; STBY high, right forward AIN1=1 AIN2=0
    ; left forward BIN1=1 BIN2=0

    ; PORTB: STBY + AIN1, AIN2 low
    ldi r16, (1<<STBY_BIT) | (1<<AIN1_BIT)
    out PORTB, r16

    ; PORTD: BIN1 high, BIN2 low
    ; keep PWM pin controlled by timer
    ldi r16, (1<<BIN1_BIT)
    out PORTD, r16

    ; Right PWM OCR1B
    clr r17
    sts OCR1BH, r17
    sts OCR1BL, r24

    ; Left PWM OCR0B
    out OCR0B, r22

    ret


MOVE_REVERSE:
    ; STBY high, right reverse AIN1=0 AIN2=1
    ; left reverse BIN1=0 BIN2=1

    ; PORTB: STBY + AIN2
    ldi r16, (1<<STBY_BIT) | (1<<AIN2_BIT)
    out PORTB, r16

    ; PORTD: BIN2 high
    ldi r16, (1<<BIN2_BIT)
    out PORTD, r16

    ; Right PWM OCR1B
    clr r17
    sts OCR1BH, r17
    sts OCR1BL, r24

    ; Left PWM OCR0B
    out OCR0B, r22

    ret


STOP_MOTORS:
    ; PWM = 0
    clr r16
    sts OCR1BH, r16
    sts OCR1BL, r16
    out OCR0B, r16

    ; STBY stays HIGH, direction pins low
    ldi r16, (1<<STBY_BIT)
    out PORTB, r16

    ldi r16, 0
    out PORTD, r16

    ret


; ============================================================
; DELAY_MS
;
; Input:
;   r25:r24 = delay in ms
; Uses ms_count timer.
; ============================================================

DELAY_MS:
    ; Save delay target in r19:r18
    mov r18, r24
    mov r19, r25

    ; Get start time
    rcall GET_MILLIS
    mov r20, r24
    mov r21, r25

DELAY_MS_LOOP:
    rcall GET_MILLIS

    ; elapsed = now - start
    mov r22, r24
    mov r23, r25
    sub r22, r20
    sbc r23, r21

    ; elapsed >= delay?
    cp r22, r18
    cpc r23, r19
    brlo DELAY_MS_LOOP

    ret

	; ============================================================
; OBSTACLE_DETECTED
; Output:
;   r16 = 1 obstacle detected
;   r16 = 0 no obstacle
; ============================================================

OBSTACLE_DETECTED:
    rcall GET_DISTANCE_CM

    ; 255 means no echo, so treat as clear
    cpi r16, 255
    breq OBSTACLE_NO

    ; if distance <= 15cm, obstacle detected
    cpi r16, OBSTACLE_DISTANCE + 1
    brlo OBSTACLE_YES

OBSTACLE_NO:
    ldi r16, 0
    ret

OBSTACLE_YES:
    ldi r16, 1
    ret


; ============================================================
; WAIT_UNTIL_CLEAR
; Robot stops until obstacle is gone
; Clear condition:
;   no echo OR distance > 20cm
; ============================================================

WAIT_UNTIL_CLEAR:
    rcall STOP_MOTORS

WAIT_CLEAR_LOOP:
    rcall STOP_MOTORS
    rcall GET_DISTANCE_CM

    ; no echo = clear
    cpi r16, 255
    breq WAIT_CLEAR_DONE

    ; if distance >= 21cm, clear
    cpi r16, CLEAR_DISTANCE + 1
    brsh WAIT_CLEAR_DONE

    ; wait 80ms and check again
    ldi r24, low(80)
    ldi r25, high(80)
    rcall DELAY_MS

    rjmp WAIT_CLEAR_LOOP

WAIT_CLEAR_DONE:
    ret

	; ============================================================
; GET_DISTANCE_CM
;
; Returns:
;   r16 = 10  near obstacle
;   r16 = 18  middle distance
;   r16 = 30  clear/far
;   r16 = 255 no echo
; ============================================================

GET_DISTANCE_CM:
    ; TRIG low
    cbi PORTC, TRIG_BIT
    rcall DELAY_5US

    ; TRIG high for 10us
    sbi PORTC, TRIG_BIT
    rcall DELAY_10US
    cbi PORTC, TRIG_BIT

    ; Wait for ECHO to become HIGH
    ldi r24, low(60000)
    ldi r25, high(60000)

WAIT_ECHO_HIGH:
    sbic PINC, ECHO_BIT
    rjmp ECHO_STARTED

    sbiw r24, 1
    brne WAIT_ECHO_HIGH

    ; timeout
    ldi r16, 255
    ret


ECHO_STARTED:
    ; Count how long ECHO stays HIGH
    clr r20
    clr r21

ECHO_HIGH_LOOP:
    sbis PINC, ECHO_BIT
    rjmp ECHO_DONE

    inc r20
brne SKIP_ECHO_COUNT_HIGH
inc r21

SKIP_ECHO_COUNT_HIGH:

    ; timeout if count reaches 30000
    ldi r18, low(30000)
    ldi r19, high(30000)

    cp r20, r18
    cpc r21, r19
    brlo ECHO_HIGH_LOOP

    ldi r16, 255
    ret


ECHO_DONE:
    ; count is in r21:r20
    ; These are approximate threshold values.

    ; count < 1800 => near, return 10cm
    ldi r18, low(1800)
    ldi r19, high(1800)

    cp r20, r18
    cpc r21, r19
    brlo DIST_NEAR

    ; count < 2600 => middle, return 18cm
    ldi r18, low(2600)
    ldi r19, high(2600)

    cp r20, r18
    cpc r21, r19
    brlo DIST_MIDDLE

    ; otherwise far
    ldi r16, 30
    ret


DIST_NEAR:
    ldi r16, 10
    ret


DIST_MIDDLE:
    ldi r16, 18
    ret

	; ============================================================
; MICROSECOND DELAYS FOR ULTRASONIC TRIGGER
; Approximate for 16MHz ATmega328P
; ============================================================

DELAY_5US:
    ldi r17, 20

D5_LOOP:
    dec r17
    brne D5_LOOP
    ret


DELAY_10US:
    ldi r17, 40

D10_LOOP:
    dec r17
    brne D10_LOOP
    ret