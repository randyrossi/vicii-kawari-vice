; SPDX-License-Identifier: GPL-2.0-or-later

.org $0801
.word $080b
.word 10
.byte $9e
.text "2064"
.byte 0
.word 0
.org $0810
entry:
sei
cld
lda #$35
sta $01
lda #$7f
sta $dc0d
sta $dd0d
lda $dc0d
lda $dd0d
lda #0
sta $d01a
sta $d015
sta $d020
sta $d021
sta $d011
sta $d038
sta $d418
sta field_count
lda #8
sta $d016
ldx #0
unlock:
lda magic,x
sta $d03f
inx
cpx #4
bne unlock
lda #$21
sta $d03f
lda #0
sta $d035
sta $d036
sta $d03a
lda #$22
sta $d039
lda #1
sta $d03b
; CPU upload ensures both halves contain a single, unchanging palette index.
lda #1
sta $d03f
lda #0
sta $d039
sta $d03a
ldy #200
upload_row:
ldx #80
lda #$11
upload_left:
sta $d03b
dex
bne upload_left
ldx #80
lda #$22
upload_right:
sta $d03b
dex
bne upload_right
dey
bne upload_row
lda #$21
sta $d03f
lda #0
sta $d03a
lda #$40
sta $d039
ldx #0
palette_init:
lda palette,x
sta $d03b
inx
cpx #64
bne palette_init
; Also initialize neutral YUV entries, for a separate composite-mode test.
lda #$20
sta $d03f
lda #$b1
sta $d039
lda #0
sta $d03b
lda #$b2
sta $d039
lda #0
sta $d03b
lda #$c1
sta $d039
lda #0
sta $d03b
lda #$c2
sta $d039
lda #0
sta $d03b
lda #$50
sta $d037
lda #$1b
sta $d011
lda #$21
sta $d03f
frame_sync:
lda $d011
bpl frame_sync
wait_zero:
lda $d011
bmi wait_zero
frame_ready:
inc field_count
; RGB/DVI displays the previous native line through the current palette.
; Source rows 51..250 therefore use palette writes on input lines 52..251.
ldy #52
ldx #$44
wait_row:
tya
cmp $d012
bne wait_row
stx $d039
lda ramp_left,y
sta $d03b
lda ramp_green,y
sta $d03b
lda #$48
sta $d039
lda ramp_right,y
sta $d03b
lda ramp_green,y
sta $d03b
iny
cpy #252
bne wait_row
jmp frame_sync
magic: .text "VIC2"
field_count: .byte 0
palette:
.byte 0,0,0,0,0,0,8,0,0,0,48,0
.byte 0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0
.byte 0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0
.byte 0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0
.byte 0,0,0,0
.org $2000
ramp_left:
.byte 12,13,14,15,16,17,18,19,20,21,22,23,24,25,26,27
.byte 28,29,30,31,32,33,34,35,36,37,38,39,40,41,42,43
.byte 44,45,46,47,48,49,50,51,52,53,54,55,56,57,58,59
.byte 60,61,62,63,0,1,2,3,4,5,6,7,8,9,10,11
.byte 12,13,14,15,16,17,18,19,20,21,22,23,24,25,26,27
.byte 28,29,30,31,32,33,34,35,36,37,38,39,40,41,42,43
.byte 44,45,46,47,48,49,50,51,52,53,54,55,56,57,58,59
.byte 60,61,62,63,0,1,2,3,4,5,6,7,8,9,10,11
.byte 12,13,14,15,16,17,18,19,20,21,22,23,24,25,26,27
.byte 28,29,30,31,32,33,34,35,36,37,38,39,40,41,42,43
.byte 44,45,46,47,48,49,50,51,52,53,54,55,56,57,58,59
.byte 60,61,62,63,0,1,2,3,4,5,6,7,8,9,10,11
.byte 12,13,14,15,16,17,18,19,20,21,22,23,24,25,26,27
.byte 28,29,30,31,32,33,34,35,36,37,38,39,40,41,42,43
.byte 44,45,46,47,48,49,50,51,52,53,54,55,56,57,58,59
.byte 60,61,62,63,0,1,2,3,4,5,6,7,8,9,10,11
.org $2100
ramp_right:
.byte 51,50,49,48,47,46,45,44,43,42,41,40,39,38,37,36
.byte 35,34,33,32,31,30,29,28,27,26,25,24,23,22,21,20
.byte 19,18,17,16,15,14,13,12,11,10,9,8,7,6,5,4
.byte 3,2,1,0,63,62,61,60,59,58,57,56,55,54,53,52
.byte 51,50,49,48,47,46,45,44,43,42,41,40,39,38,37,36
.byte 35,34,33,32,31,30,29,28,27,26,25,24,23,22,21,20
.byte 19,18,17,16,15,14,13,12,11,10,9,8,7,6,5,4
.byte 3,2,1,0,63,62,61,60,59,58,57,56,55,54,53,52
.byte 51,50,49,48,47,46,45,44,43,42,41,40,39,38,37,36
.byte 35,34,33,32,31,30,29,28,27,26,25,24,23,22,21,20
.byte 19,18,17,16,15,14,13,12,11,10,9,8,7,6,5,4
.byte 3,2,1,0,63,62,61,60,59,58,57,56,55,54,53,52
.byte 51,50,49,48,47,46,45,44,43,42,41,40,39,38,37,36
.byte 35,34,33,32,31,30,29,28,27,26,25,24,23,22,21,20
.byte 19,18,17,16,15,14,13,12,11,10,9,8,7,6,5,4
.byte 3,2,1,0,63,62,61,60,59,58,57,56,55,54,53,52
.org $2200
ramp_green:
.byte 48,48,48,48,48,48,48,48,48,48,48,48,48,48,48,48
.byte 48,48,48,48,48,48,48,48,48,48,48,48,48,48,48,48
.byte 48,48,48,48,48,48,48,48,48,48,48,48,48,48,48,48
.byte 48,48,48,48,0,0,0,0,0,0,0,0,0,0,0,0
.byte 0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0
.byte 0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0
.byte 0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0
.byte 0,0,0,0,16,16,16,16,16,16,16,16,16,16,16,16
.byte 16,16,16,16,16,16,16,16,16,16,16,16,16,16,16,16
.byte 16,16,16,16,16,16,16,16,16,16,16,16,16,16,16,16
.byte 16,16,16,16,16,16,16,16,16,16,16,16,16,16,16,16
.byte 16,16,16,16,32,32,32,32,32,32,32,32,32,32,32,32
.byte 32,32,32,32,32,32,32,32,32,32,32,32,32,32,32,32
.byte 32,32,32,32,32,32,32,32,32,32,32,32,32,32,32,32
.byte 32,32,32,32,32,32,32,32,32,32,32,32,32,32,32,32
.byte 32,32,32,32,48,48,48,48,48,48,48,48,48,48,48,48
