	.issue_mode single
	.file	"ptp_message.cpp"
	.text
	.globl	_ZN4padl3ptp12parse_headerENSt3__14spanIKhLj4294967295EEE
	.p2align	1
	.type	_ZN4padl3ptp12parse_headerENSt3__14spanIKhLj4294967295EEE,@function
	.cc_top _ZN4padl3ptp12parse_headerENSt3__14spanIKhLj4294967295EEE.function,_ZN4padl3ptp12parse_headerENSt3__14spanIKhLj4294967295EEE
	.p2align 2
_ZN4padl3ptp12parse_headerENSt3__14spanIKhLj4294967295EEE:
	ENTSP_lu6 24
	stw r4, sp[23]
	stw r5, sp[22]
	stw r6, sp[21]
	stw r7, sp[20]
	stw r8, sp[19]
	stw r9, sp[18]
	mov r4, r0
	ldw r0, r1[0]
	stw r0, sp[1]
	ldw r0, r1[1]
	stw r0, sp[2]
	ldaw r7, sp[9]
	ldc r0, 2
	or r8, r7, r0
	ldc r6, 0
	ldc r5, 34
	mov r0, r7
	mov r1, r6
	mov r2, r5
	bl memset
	ldw r0, sp[1]
	ldw r9, sp[2]
	stw r9, sp[4]
	stw r0, sp[3]
	stw r9, sp[6]
	stw r0, sp[5]
	stw r6, sp[7]
	bl _ZNSt3__115system_categoryEv
	stw r0, sp[8]
	ldaw r0, sp[3]
	mov r1, r7
	bl _ZN9statusbar25BufferDeserializerBuilder5parseIN4padl3ptp13MessageHeaderEQaaaasr3stdE23is_trivially_copyable_vIT_Entsr6traitsE18SerializableStructIS5_Entsr6traitsE7StdSpanIS5_EEERS0_PS5_
	ld16s r0, r8[r6]
	byterev r0, r0
	shr r0, r0, 16
	lsu r0, r9, r0
	bt r0, .LBB0_5
	mkmsk r8, 1
	or r0, r7, r8
	ld8u r0, r0[r6]
	zext r0, 4
	eq r0, r0, 2
	bf r0, .LBB0_5
	ld8u r0, r7[r6]
	mkmsk r1, 4
	lsu r0, r1, r0
	bt r0, .LBB0_5
	ldw r0, sp[7]
	bt r0, .LBB0_5
	ldaw r1, sp[9]
	ldc r2, 34
	mov r0, r4
	bl memcpy
	mov r6, r8
	bu .LBB0_6
.LBB0_5:
	st8 r6, r4[r6]
.LBB0_6:
	st8 r6, r4[r5]
	ldw r9, sp[18]
	ldw r8, sp[19]
	ldw r7, sp[20]
	ldw r6, sp[21]
	ldw r5, sp[22]
	ldw r4, sp[23]
	retsp 24
	.cc_bottom _ZN4padl3ptp12parse_headerENSt3__14spanIKhLj4294967295EEE.function
.Lfunc_end0:
	.size	_ZN4padl3ptp12parse_headerENSt3__14spanIKhLj4294967295EEE, .Lfunc_end0-_ZN4padl3ptp12parse_headerENSt3__14spanIKhLj4294967295EEE

	.weak	_ZN9statusbar25BufferDeserializerBuilder5parseIN4padl3ptp13MessageHeaderEQaaaasr3stdE23is_trivially_copyable_vIT_Entsr6traitsE18SerializableStructIS5_Entsr6traitsE7StdSpanIS5_EEERS0_PS5_
	.p2align	1
	.type	_ZN9statusbar25BufferDeserializerBuilder5parseIN4padl3ptp13MessageHeaderEQaaaasr3stdE23is_trivially_copyable_vIT_Entsr6traitsE18SerializableStructIS5_Entsr6traitsE7StdSpanIS5_EEERS0_PS5_,@function
	.cc_top _ZN9statusbar25BufferDeserializerBuilder5parseIN4padl3ptp13MessageHeaderEQaaaasr3stdE23is_trivially_copyable_vIT_Entsr6traitsE18SerializableStructIS5_Entsr6traitsE7StdSpanIS5_EEERS0_PS5_.function,_ZN9statusbar25BufferDeserializerBuilder5parseIN4padl3ptp13MessageHeaderEQaaaasr3stdE23is_trivially_copyable_vIT_Entsr6traitsE18SerializableStructIS5_Entsr6traitsE7StdSpanIS5_EEERS0_PS5_
	.p2align 2
_ZN9statusbar25BufferDeserializerBuilder5parseIN4padl3ptp13MessageHeaderEQaaaasr3stdE23is_trivially_copyable_vIT_Entsr6traitsE18SerializableStructIS5_Entsr6traitsE7StdSpanIS5_EEERS0_PS5_:
	ENTSP_lu6 6
	stw r4, sp[5]
	stw r5, sp[4]
	mov r2, r1
	mov r4, r0
	ldw r0, r4[4]
	bt r0, .LBB1_3
	ldaw r5, sp[1]
	mov r0, r5
	mov r1, r4
	bl _ZN9statusbar18BufferDeserializer5parseIN4padl3ptp13MessageHeaderEQaaaasr3stdE23is_trivially_copyable_vIT_Entsr6traitsE18SerializableStructIS5_Entsr6traitsE7StdSpanIS5_EEENSt3__18expectedIvNS6_10error_codeEEEPS5_
	ldc r0, 8
	ld8u r0, r5[r0]
	bt r0, .LBB1_3
	ldw r0, sp[1]
	ldw r1, sp[2]
	stw r1, r4[5]
	stw r0, r4[4]
.LBB1_3:
	mov r0, r4
	ldw r5, sp[4]
	ldw r4, sp[5]
	retsp 6
	.cc_bottom _ZN9statusbar25BufferDeserializerBuilder5parseIN4padl3ptp13MessageHeaderEQaaaasr3stdE23is_trivially_copyable_vIT_Entsr6traitsE18SerializableStructIS5_Entsr6traitsE7StdSpanIS5_EEERS0_PS5_.function
.Lfunc_end1:
	.size	_ZN9statusbar25BufferDeserializerBuilder5parseIN4padl3ptp13MessageHeaderEQaaaasr3stdE23is_trivially_copyable_vIT_Entsr6traitsE18SerializableStructIS5_Entsr6traitsE7StdSpanIS5_EEERS0_PS5_, .Lfunc_end1-_ZN9statusbar25BufferDeserializerBuilder5parseIN4padl3ptp13MessageHeaderEQaaaasr3stdE23is_trivially_copyable_vIT_Entsr6traitsE18SerializableStructIS5_Entsr6traitsE7StdSpanIS5_EEERS0_PS5_

	.globl	_ZN4padl3ptp23parse_timestamp_messageENSt3__14spanIKhLj4294967295EEE
	.p2align	1
	.type	_ZN4padl3ptp23parse_timestamp_messageENSt3__14spanIKhLj4294967295EEE,@function
	.cc_top _ZN4padl3ptp23parse_timestamp_messageENSt3__14spanIKhLj4294967295EEE.function,_ZN4padl3ptp23parse_timestamp_messageENSt3__14spanIKhLj4294967295EEE
	.p2align 2
_ZN4padl3ptp23parse_timestamp_messageENSt3__14spanIKhLj4294967295EEE:
	ENTSP_lu6 26
	stw r4, sp[25]
	stw r5, sp[24]
	stw r6, sp[23]
	stw r7, sp[22]
	stw r8, sp[21]
	stw r9, sp[20]
	mov r4, r0
	ldw r8, r1[1]
	stw r8, sp[2]
	ldw r9, r1[0]
	stw r9, sp[1]
	ldaw r7, sp[9]
	ldc r6, 0
	ldc r5, 44
	mov r0, r7
	mov r1, r6
	mov r2, r5
	bl memset
	stw r8, sp[4]
	stw r9, sp[3]
	stw r8, sp[6]
	stw r9, sp[5]
	stw r6, sp[7]
	bl _ZNSt3__115system_categoryEv
	stw r0, sp[8]
	ldaw r0, sp[3]
	mov r1, r7
	bl _ZN9statusbar25BufferDeserializerBuilder5parseIN4padl3ptp16TimestampMessageEQaaaasr3stdE23is_trivially_copyable_vIT_Entsr6traitsE18SerializableStructIS5_Entsr6traitsE7StdSpanIS5_EEERS0_PS5_
	ldw r0, sp[7]
	bt r0, .LBB2_2
	ldc r0, 2
	or r0, r7, r0
	ldc r1, 0
	ld16s r0, r0[r1]
	byterev r0, r0
	shr r0, r0, 16
	ldc r1, 43
	lsu r0, r1, r0
	bt r0, .LBB2_3
.LBB2_2:
	st8 r6, r4[r6]
.LBB2_4:
	st8 r6, r4[r5]
	ldw r9, sp[20]
	ldw r8, sp[21]
	ldw r7, sp[22]
	ldw r6, sp[23]
	ldw r5, sp[24]
	ldw r4, sp[25]
	retsp 26
.LBB2_3:
	ldaw r1, sp[9]
	ldc r2, 44
	mov r0, r4
	bl memcpy
	mkmsk r6, 1
	bu .LBB2_4
	.cc_bottom _ZN4padl3ptp23parse_timestamp_messageENSt3__14spanIKhLj4294967295EEE.function
.Lfunc_end2:
	.size	_ZN4padl3ptp23parse_timestamp_messageENSt3__14spanIKhLj4294967295EEE, .Lfunc_end2-_ZN4padl3ptp23parse_timestamp_messageENSt3__14spanIKhLj4294967295EEE

	.globl	_ZN4padl3ptp16parse_delay_respENSt3__14spanIKhLj4294967295EEE
	.p2align	1
	.type	_ZN4padl3ptp16parse_delay_respENSt3__14spanIKhLj4294967295EEE,@function
	.cc_top _ZN4padl3ptp16parse_delay_respENSt3__14spanIKhLj4294967295EEE.function,_ZN4padl3ptp16parse_delay_respENSt3__14spanIKhLj4294967295EEE
	.p2align 2
_ZN4padl3ptp16parse_delay_respENSt3__14spanIKhLj4294967295EEE:
	ENTSP_lu6 30
	stw r4, sp[28]
	stw r5, sp[27]
	stw r6, sp[26]
	stw r7, sp[25]
	stw r8, sp[24]
	stw r9, sp[23]
	mov r4, r0
	ldw r8, r1[1]
	stw r8, sp[2]
	ldw r9, r1[0]
	stw r9, sp[1]
	ldaw r7, sp[9]
	ldc r6, 0
	ldc r5, 54
	mov r0, r7
	mov r1, r6
	mov r2, r5
	bl memset
	stw r8, sp[4]
	stw r9, sp[3]
	stw r8, sp[6]
	stw r9, sp[5]
	stw r6, sp[7]
	bl _ZNSt3__115system_categoryEv
	stw r0, sp[8]
	ldaw r0, sp[3]
	mov r1, r7
	bl _ZN9statusbar25BufferDeserializerBuilder5parseIN4padl3ptp16DelayRespMessageEQaaaasr3stdE23is_trivially_copyable_vIT_Entsr6traitsE18SerializableStructIS5_Entsr6traitsE7StdSpanIS5_EEERS0_PS5_
	ldw r0, sp[7]
	bt r0, .LBB3_2
	ldc r0, 2
	or r0, r7, r0
	ldc r1, 0
	ld16s r0, r0[r1]
	byterev r0, r0
	shr r0, r0, 16
	ldc r1, 53
	lsu r0, r1, r0
	bt r0, .LBB3_3
.LBB3_2:
	st8 r6, r4[r6]
.LBB3_4:
	st8 r6, r4[r5]
	ldw r9, sp[23]
	ldw r8, sp[24]
	ldw r7, sp[25]
	ldw r6, sp[26]
	ldw r5, sp[27]
	ldw r4, sp[28]
	retsp 30
.LBB3_3:
	ldaw r1, sp[9]
	ldc r2, 54
	mov r0, r4
	bl memcpy
	mkmsk r6, 1
	bu .LBB3_4
	.cc_bottom _ZN4padl3ptp16parse_delay_respENSt3__14spanIKhLj4294967295EEE.function
.Lfunc_end3:
	.size	_ZN4padl3ptp16parse_delay_respENSt3__14spanIKhLj4294967295EEE, .Lfunc_end3-_ZN4padl3ptp16parse_delay_respENSt3__14spanIKhLj4294967295EEE

	.globl	_ZN4padl3ptp14parse_announceENSt3__14spanIKhLj4294967295EEE
	.p2align	1
	.type	_ZN4padl3ptp14parse_announceENSt3__14spanIKhLj4294967295EEE,@function
	.cc_top _ZN4padl3ptp14parse_announceENSt3__14spanIKhLj4294967295EEE.function,_ZN4padl3ptp14parse_announceENSt3__14spanIKhLj4294967295EEE
	.p2align 2
_ZN4padl3ptp14parse_announceENSt3__14spanIKhLj4294967295EEE:
	ENTSP_lu6 32
	stw r4, sp[30]
	stw r5, sp[29]
	stw r6, sp[28]
	stw r7, sp[27]
	stw r8, sp[26]
	stw r9, sp[25]
	mov r4, r0
	ldw r8, r1[1]
	stw r8, sp[2]
	ldw r9, r1[0]
	stw r9, sp[1]
	ldaw r7, sp[9]
	ldc r6, 0
	ldc r5, 64
	mov r0, r7
	mov r1, r6
	mov r2, r5
	bl memset
	stw r8, sp[4]
	stw r9, sp[3]
	stw r8, sp[6]
	stw r9, sp[5]
	stw r6, sp[7]
	bl _ZNSt3__115system_categoryEv
	stw r0, sp[8]
	ldaw r0, sp[3]
	mov r1, r7
	bl _ZN9statusbar25BufferDeserializerBuilder5parseIN4padl3ptp15AnnounceMessageEQaaaasr3stdE23is_trivially_copyable_vIT_Entsr6traitsE18SerializableStructIS5_Entsr6traitsE7StdSpanIS5_EEERS0_PS5_
	ldw r0, sp[7]
	bt r0, .LBB4_2
	ldc r0, 2
	or r0, r7, r0
	ldc r1, 0
	ld16s r0, r0[r1]
	byterev r0, r0
	shr r0, r0, 16
	mkmsk r1, 6
	lsu r0, r1, r0
	bt r0, .LBB4_3
.LBB4_2:
	st8 r6, r4[r6]
.LBB4_4:
	st8 r6, r4[r5]
	ldw r9, sp[25]
	ldw r8, sp[26]
	ldw r7, sp[27]
	ldw r6, sp[28]
	ldw r5, sp[29]
	ldw r4, sp[30]
	retsp 32
.LBB4_3:
	ldaw r1, sp[9]
	ldc r2, 64
	mov r0, r4
	bl memcpy
	mkmsk r6, 1
	bu .LBB4_4
	.cc_bottom _ZN4padl3ptp14parse_announceENSt3__14spanIKhLj4294967295EEE.function
.Lfunc_end4:
	.size	_ZN4padl3ptp14parse_announceENSt3__14spanIKhLj4294967295EEE, .Lfunc_end4-_ZN4padl3ptp14parse_announceENSt3__14spanIKhLj4294967295EEE

	.section	.cp.rodata.cst4,"aMc",@progbits,4
	.p2align	2
.LCPI5_0:
	.long	999999999
.LCPI5_1:
	.long	1000000000
	.text
	.globl	_ZN4padl3ptp14to_nanosecondsERKNS0_9TimestampE
	.p2align	1
	.type	_ZN4padl3ptp14to_nanosecondsERKNS0_9TimestampE,@function
	.cc_top _ZN4padl3ptp14to_nanosecondsERKNS0_9TimestampE.function,_ZN4padl3ptp14to_nanosecondsERKNS0_9TimestampE
	.p2align 2
_ZN4padl3ptp14to_nanosecondsERKNS0_9TimestampE:
	ENTSP_lu6 8
	stw r4, sp[7]
	stw r5, sp[6]
	stw r6, sp[5]
	stw r7, sp[4]
	stw r8, sp[3]
	stw r9, sp[2]
	stw r10, sp[1]
	mov r6, r1
	mov r4, r0
	ldc r7, 0
	ld8u r9, r6[r7]
	mkmsk r8, 1
	ld8u r10, r6[r8]
	add r0, r6, 2
	bl __misaligned_load
	mov r5, r0
	add r0, r6, 6
	bl __misaligned_load
	byterev r0, r0
	ldw r1, cp[.LCPI5_0]
	lsu r1, r1, r0
	bt r1, .LBB5_5
	shl r1, r10, 8
	or r1, r1, r9
	byterev r1, r1
	shr r2, r1, 16
	byterev r1, r5
	eq r3, r2, 2
	bt r3, .LBB5_2
	ldc r3, 2
	lsu r3, r2, r3
	bf r3, .LBB5_5
.LBB5_6:
	ldw r3, cp[.LCPI5_1]
	mul r2, r2, r3
	maccu r7, r0, r1, r3
	add r1, r7, r2
	stw r0, r4[0]
	stw r1, r4[1]
	mov r7, r8
	bu .LBB5_7
.LBB5_2:
	eq r3, r1, 0
	bt r3, .LBB5_6
.LBB5_5:
	st8 r7, r4[r7]
.LBB5_7:
	ldc r0, 8
	st8 r7, r4[r0]
	ldw r10, sp[1]
	ldw r9, sp[2]
	ldw r8, sp[3]
	ldw r7, sp[4]
	ldw r6, sp[5]
	ldw r5, sp[6]
	ldw r4, sp[7]
	retsp 8
	.cc_bottom _ZN4padl3ptp14to_nanosecondsERKNS0_9TimestampE.function
.Lfunc_end5:
	.size	_ZN4padl3ptp14to_nanosecondsERKNS0_9TimestampE, .Lfunc_end5-_ZN4padl3ptp14to_nanosecondsERKNS0_9TimestampE

	.section	.cp.rodata.cst4,"aMc",@progbits,4
	.p2align	2
.LCPI6_0:
	.long	1000000000
	.text
	.globl	_ZN4padl3ptp12to_timestampEx
	.p2align	1
	.type	_ZN4padl3ptp12to_timestampEx,@function
	.cc_top _ZN4padl3ptp12to_timestampEx.function,_ZN4padl3ptp12to_timestampEx
	.p2align 2
_ZN4padl3ptp12to_timestampEx:
	ENTSP_lu6 6
	stw r4, sp[5]
	stw r5, sp[4]
	stw r6, sp[3]
	stw r7, sp[2]
	stw r8, sp[1]
	mov r4, r0
	ashr r0, r2, 32
	ldc r5, 0
	mov r6, r5
	bt r0, .LBB6_2
	mov r6, r1
.LBB6_2:
	lss r0, r5, r2
	bt r0, .LBB6_4
	mov r2, r5
.LBB6_4:
	ldw r7, cp[.LCPI6_0]
	mov r0, r6
	mov r1, r2
	mov r2, r7
	mov r3, r5
	bl __udivdi3
	mov r8, r0
	zext r1, 2
	mkmsk r0, 1
	st8 r1, r4[r0]
	st8 r5, r4[r5]
	add r0, r4, 2
	byterev r1, r8
	bl __misaligned_store
	add r0, r4, 6
	mul r1, r8, r7
	lsub r2, r1, r6, r1, r5
	byterev r1, r1
	bl __misaligned_store
	ldw r8, sp[1]
	ldw r7, sp[2]
	ldw r6, sp[3]
	ldw r5, sp[4]
	ldw r4, sp[5]
	retsp 6
	.cc_bottom _ZN4padl3ptp12to_timestampEx.function
.Lfunc_end6:
	.size	_ZN4padl3ptp12to_timestampEx, .Lfunc_end6-_ZN4padl3ptp12to_timestampEx

	.globl	_ZN4padl3ptp11make_headerENS0_11MessageTypeEhRKNS0_12PortIdentityEt
	.p2align	1
	.type	_ZN4padl3ptp11make_headerENS0_11MessageTypeEhRKNS0_12PortIdentityEt,@function
	.cc_top _ZN4padl3ptp11make_headerENS0_11MessageTypeEhRKNS0_12PortIdentityEt.function,_ZN4padl3ptp11make_headerENS0_11MessageTypeEhRKNS0_12PortIdentityEt
	.p2align 2
_ZN4padl3ptp11make_headerENS0_11MessageTypeEhRKNS0_12PortIdentityEt:
	ENTSP_lu6 8
	stw r4, sp[7]
	stw r5, sp[6]
	stw r6, sp[5]
	stw r7, sp[4]
	stw r8, sp[3]
	stw r9, sp[2]
	stw r10, sp[1]
	mov r7, r3
	mov r6, r1
	mov r4, r0
	ldc r5, 0
	st8 r6, r4[r5]
	mkmsk r9, 1
	ldc r0, 2
	st8 r0, r4[r9]
	eq r1, r6, 9
	bt r1, .LBB7_1
	ldc r1, 11264
	bu .LBB7_3
.LBB7_1:
	ldc r1, 13824
.LBB7_3:
	ldw r10, sp[9]
	eq r3, r6, 11
	bf r3, .LBB7_5
	ldc r1, 16384
.LBB7_5:
	st8 r1, r4[r0]
	shr r0, r1, 8
	mkmsk r1, 2
	st8 r0, r4[r1]
	ldc r0, 4
	st8 r2, r4[r0]
	add r0, r4, 5
	ldaw r8, r4[5]
	mkmsk r2, 4
	mov r1, r5
	bl memset
	ldc r2, 10
	mov r0, r8
	mov r1, r7
	bl memcpy
	ldc r0, 30
	add r1, r4, r0
	byterev r2, r10
	shr r3, r2, 16
	shr r2, r2, 24
	st8 r2, r1[r9]
	st8 r3, r4[r0]
	ldc r0, 9
	lsu r0, r0, r6
	bt r0, .LBB7_6
	ldaw r11, cp[.Lswitch.table._ZN4padl3ptp11make_headerENS0_11MessageTypeEhRKNS0_12PortIdentityEt]
	ld8u r0, r6[r11]
	bu .LBB7_8
.LBB7_6:
	ldc r0, 5
.LBB7_8:
	ldc r1, 32
	st8 r0, r4[r1]
	ldc r0, 33
	st8 r5, r4[r0]
	ldw r10, sp[1]
	ldw r9, sp[2]
	ldw r8, sp[3]
	ldw r7, sp[4]
	ldw r6, sp[5]
	ldw r5, sp[6]
	ldw r4, sp[7]
	retsp 8
	.cc_bottom _ZN4padl3ptp11make_headerENS0_11MessageTypeEhRKNS0_12PortIdentityEt.function
.Lfunc_end7:
	.size	_ZN4padl3ptp11make_headerENS0_11MessageTypeEhRKNS0_12PortIdentityEt, .Lfunc_end7-_ZN4padl3ptp11make_headerENS0_11MessageTypeEhRKNS0_12PortIdentityEt

	.globl	_ZN4padl3ptp19make_clock_identityERKNSt3__15arrayIhLj6EEE
	.p2align	1
	.type	_ZN4padl3ptp19make_clock_identityERKNSt3__15arrayIhLj6EEE,@function
	.cc_top _ZN4padl3ptp19make_clock_identityERKNSt3__15arrayIhLj6EEE.function,_ZN4padl3ptp19make_clock_identityERKNSt3__15arrayIhLj6EEE
	.p2align 2
_ZN4padl3ptp19make_clock_identityERKNSt3__15arrayIhLj6EEE:
	ENTSP_lu6 0
	ldc r2, 0
	ld8u r3, r1[r2]
	st8 r3, r0[r2]
	mkmsk r2, 1
	ld8u r3, r1[r2]
	st8 r3, r0[r2]
	ldc r2, 2
	ld8u r3, r1[r2]
	st8 r3, r0[r2]
	mkmsk r2, 2
	mkmsk r3, 8
	st8 r3, r0[r2]
	ldc r3, 4
	ldc r11, 254
	st8 r11, r0[r3]
	ld8u r2, r1[r2]
	ldc r11, 5
	st8 r2, r0[r11]
	ld8u r2, r1[r3]
	ldc r3, 6
	st8 r2, r0[r3]
	ld8u r1, r1[r11]
	mkmsk r2, 3
	st8 r1, r0[r2]
	retsp 0
	.cc_bottom _ZN4padl3ptp19make_clock_identityERKNSt3__15arrayIhLj6EEE.function
.Lfunc_end8:
	.size	_ZN4padl3ptp19make_clock_identityERKNSt3__15arrayIhLj6EEE, .Lfunc_end8-_ZN4padl3ptp19make_clock_identityERKNSt3__15arrayIhLj6EEE

	.section	.cp.rodata.cst4,"aMc",@progbits,4
	.p2align	2
.LCPI9_0:
	.long	4294967262
	.text
	.weak	_ZN9statusbar18BufferDeserializer5parseIN4padl3ptp13MessageHeaderEQaaaasr3stdE23is_trivially_copyable_vIT_Entsr6traitsE18SerializableStructIS5_Entsr6traitsE7StdSpanIS5_EEENSt3__18expectedIvNS6_10error_codeEEEPS5_
	.p2align	1
	.type	_ZN9statusbar18BufferDeserializer5parseIN4padl3ptp13MessageHeaderEQaaaasr3stdE23is_trivially_copyable_vIT_Entsr6traitsE18SerializableStructIS5_Entsr6traitsE7StdSpanIS5_EEENSt3__18expectedIvNS6_10error_codeEEEPS5_,@function
	.cc_top _ZN9statusbar18BufferDeserializer5parseIN4padl3ptp13MessageHeaderEQaaaasr3stdE23is_trivially_copyable_vIT_Entsr6traitsE18SerializableStructIS5_Entsr6traitsE7StdSpanIS5_EEENSt3__18expectedIvNS6_10error_codeEEEPS5_.function,_ZN9statusbar18BufferDeserializer5parseIN4padl3ptp13MessageHeaderEQaaaasr3stdE23is_trivially_copyable_vIT_Entsr6traitsE18SerializableStructIS5_Entsr6traitsE7StdSpanIS5_EEENSt3__18expectedIvNS6_10error_codeEEEPS5_
	.p2align 2
_ZN9statusbar18BufferDeserializer5parseIN4padl3ptp13MessageHeaderEQaaaasr3stdE23is_trivially_copyable_vIT_Entsr6traitsE18SerializableStructIS5_Entsr6traitsE7StdSpanIS5_EEENSt3__18expectedIvNS6_10error_codeEEEPS5_:
	ENTSP_lu6 4
	stw r4, sp[3]
	stw r5, sp[2]
	stw r6, sp[1]
	mov r5, r1
	mov r4, r0
	ldw r0, r5[3]
	ldc r1, 33
	lsu r0, r1, r0
	bt r0, .LBB9_2
	mkmsk r1, 2
	mov r0, r4
	bl _ZNSt3__110error_codeC2B8nn200100IN9statusbar11BufferErrorETnNS_9enable_ifIXsr18is_error_code_enumIT_EE5valueEiE4typeELi0EEES5_
	ldc r0, 0
	bu .LBB9_3
.LBB9_2:
	ldw r1, r5[2]
	ldc r6, 34
	mov r0, r2
	mov r2, r6
	bl memcpy
	ldw r0, r5[3]
	ldw r1, cp[.LCPI9_0]
	add r0, r0, r1
	ldw r1, r5[2]
	add r1, r1, r6
	stw r1, r5[2]
	stw r0, r5[3]
	mkmsk r0, 1
.LBB9_3:
	ldc r1, 8
	st8 r0, r4[r1]
	ldw r6, sp[1]
	ldw r5, sp[2]
	ldw r4, sp[3]
	retsp 4
	.cc_bottom _ZN9statusbar18BufferDeserializer5parseIN4padl3ptp13MessageHeaderEQaaaasr3stdE23is_trivially_copyable_vIT_Entsr6traitsE18SerializableStructIS5_Entsr6traitsE7StdSpanIS5_EEENSt3__18expectedIvNS6_10error_codeEEEPS5_.function
.Lfunc_end9:
	.size	_ZN9statusbar18BufferDeserializer5parseIN4padl3ptp13MessageHeaderEQaaaasr3stdE23is_trivially_copyable_vIT_Entsr6traitsE18SerializableStructIS5_Entsr6traitsE7StdSpanIS5_EEENSt3__18expectedIvNS6_10error_codeEEEPS5_, .Lfunc_end9-_ZN9statusbar18BufferDeserializer5parseIN4padl3ptp13MessageHeaderEQaaaasr3stdE23is_trivially_copyable_vIT_Entsr6traitsE18SerializableStructIS5_Entsr6traitsE7StdSpanIS5_EEENSt3__18expectedIvNS6_10error_codeEEEPS5_

	.weak	_ZNSt3__110error_codeC2B8nn200100IN9statusbar11BufferErrorETnNS_9enable_ifIXsr18is_error_code_enumIT_EE5valueEiE4typeELi0EEES5_
	.p2align	1
	.type	_ZNSt3__110error_codeC2B8nn200100IN9statusbar11BufferErrorETnNS_9enable_ifIXsr18is_error_code_enumIT_EE5valueEiE4typeELi0EEES5_,@function
	.cc_top _ZNSt3__110error_codeC2B8nn200100IN9statusbar11BufferErrorETnNS_9enable_ifIXsr18is_error_code_enumIT_EE5valueEiE4typeELi0EEES5_.function,_ZNSt3__110error_codeC2B8nn200100IN9statusbar11BufferErrorETnNS_9enable_ifIXsr18is_error_code_enumIT_EE5valueEiE4typeELi0EEES5_
	.p2align 2
_ZNSt3__110error_codeC2B8nn200100IN9statusbar11BufferErrorETnNS_9enable_ifIXsr18is_error_code_enumIT_EE5valueEiE4typeELi0EEES5_:
	ENTSP_lu6 4
	stw r4, sp[3]
	mov r4, r0
	ldaw r0, sp[1]
	bl _ZN9statusbar15make_error_codeENS_11BufferErrorE
	ldw r0, sp[1]
	ldw r1, sp[2]
	stw r1, r4[1]
	stw r0, r4[0]
	ldw r4, sp[3]
	retsp 4
	.cc_bottom _ZNSt3__110error_codeC2B8nn200100IN9statusbar11BufferErrorETnNS_9enable_ifIXsr18is_error_code_enumIT_EE5valueEiE4typeELi0EEES5_.function
.Lfunc_end10:
	.size	_ZNSt3__110error_codeC2B8nn200100IN9statusbar11BufferErrorETnNS_9enable_ifIXsr18is_error_code_enumIT_EE5valueEiE4typeELi0EEES5_, .Lfunc_end10-_ZNSt3__110error_codeC2B8nn200100IN9statusbar11BufferErrorETnNS_9enable_ifIXsr18is_error_code_enumIT_EE5valueEiE4typeELi0EEES5_

	.weak	_ZN9statusbar25BufferDeserializerBuilder5parseIN4padl3ptp16TimestampMessageEQaaaasr3stdE23is_trivially_copyable_vIT_Entsr6traitsE18SerializableStructIS5_Entsr6traitsE7StdSpanIS5_EEERS0_PS5_
	.p2align	1
	.type	_ZN9statusbar25BufferDeserializerBuilder5parseIN4padl3ptp16TimestampMessageEQaaaasr3stdE23is_trivially_copyable_vIT_Entsr6traitsE18SerializableStructIS5_Entsr6traitsE7StdSpanIS5_EEERS0_PS5_,@function
	.cc_top _ZN9statusbar25BufferDeserializerBuilder5parseIN4padl3ptp16TimestampMessageEQaaaasr3stdE23is_trivially_copyable_vIT_Entsr6traitsE18SerializableStructIS5_Entsr6traitsE7StdSpanIS5_EEERS0_PS5_.function,_ZN9statusbar25BufferDeserializerBuilder5parseIN4padl3ptp16TimestampMessageEQaaaasr3stdE23is_trivially_copyable_vIT_Entsr6traitsE18SerializableStructIS5_Entsr6traitsE7StdSpanIS5_EEERS0_PS5_
	.p2align 2
_ZN9statusbar25BufferDeserializerBuilder5parseIN4padl3ptp16TimestampMessageEQaaaasr3stdE23is_trivially_copyable_vIT_Entsr6traitsE18SerializableStructIS5_Entsr6traitsE7StdSpanIS5_EEERS0_PS5_:
	ENTSP_lu6 6
	stw r4, sp[5]
	stw r5, sp[4]
	mov r2, r1
	mov r4, r0
	ldw r0, r4[4]
	bt r0, .LBB11_3
	ldaw r5, sp[1]
	mov r0, r5
	mov r1, r4
	bl _ZN9statusbar18BufferDeserializer5parseIN4padl3ptp16TimestampMessageEQaaaasr3stdE23is_trivially_copyable_vIT_Entsr6traitsE18SerializableStructIS5_Entsr6traitsE7StdSpanIS5_EEENSt3__18expectedIvNS6_10error_codeEEEPS5_
	ldc r0, 8
	ld8u r0, r5[r0]
	bt r0, .LBB11_3
	ldw r0, sp[1]
	ldw r1, sp[2]
	stw r1, r4[5]
	stw r0, r4[4]
.LBB11_3:
	mov r0, r4
	ldw r5, sp[4]
	ldw r4, sp[5]
	retsp 6
	.cc_bottom _ZN9statusbar25BufferDeserializerBuilder5parseIN4padl3ptp16TimestampMessageEQaaaasr3stdE23is_trivially_copyable_vIT_Entsr6traitsE18SerializableStructIS5_Entsr6traitsE7StdSpanIS5_EEERS0_PS5_.function
.Lfunc_end11:
	.size	_ZN9statusbar25BufferDeserializerBuilder5parseIN4padl3ptp16TimestampMessageEQaaaasr3stdE23is_trivially_copyable_vIT_Entsr6traitsE18SerializableStructIS5_Entsr6traitsE7StdSpanIS5_EEERS0_PS5_, .Lfunc_end11-_ZN9statusbar25BufferDeserializerBuilder5parseIN4padl3ptp16TimestampMessageEQaaaasr3stdE23is_trivially_copyable_vIT_Entsr6traitsE18SerializableStructIS5_Entsr6traitsE7StdSpanIS5_EEERS0_PS5_

	.weak	_ZN9statusbar18BufferDeserializer5parseIN4padl3ptp16TimestampMessageEQaaaasr3stdE23is_trivially_copyable_vIT_Entsr6traitsE18SerializableStructIS5_Entsr6traitsE7StdSpanIS5_EEENSt3__18expectedIvNS6_10error_codeEEEPS5_
	.p2align	1
	.type	_ZN9statusbar18BufferDeserializer5parseIN4padl3ptp16TimestampMessageEQaaaasr3stdE23is_trivially_copyable_vIT_Entsr6traitsE18SerializableStructIS5_Entsr6traitsE7StdSpanIS5_EEENSt3__18expectedIvNS6_10error_codeEEEPS5_,@function
	.cc_top _ZN9statusbar18BufferDeserializer5parseIN4padl3ptp16TimestampMessageEQaaaasr3stdE23is_trivially_copyable_vIT_Entsr6traitsE18SerializableStructIS5_Entsr6traitsE7StdSpanIS5_EEENSt3__18expectedIvNS6_10error_codeEEEPS5_.function,_ZN9statusbar18BufferDeserializer5parseIN4padl3ptp16TimestampMessageEQaaaasr3stdE23is_trivially_copyable_vIT_Entsr6traitsE18SerializableStructIS5_Entsr6traitsE7StdSpanIS5_EEENSt3__18expectedIvNS6_10error_codeEEEPS5_
	.p2align 2
_ZN9statusbar18BufferDeserializer5parseIN4padl3ptp16TimestampMessageEQaaaasr3stdE23is_trivially_copyable_vIT_Entsr6traitsE18SerializableStructIS5_Entsr6traitsE7StdSpanIS5_EEENSt3__18expectedIvNS6_10error_codeEEEPS5_:
	ENTSP_lu6 4
	stw r4, sp[2]
	stw r5, sp[1]
	mov r5, r1
	mov r4, r0
	ldw r0, r5[3]
	ldc r1, 43
	lsu r0, r1, r0
	bt r0, .LBB12_2
	mkmsk r1, 2
	mov r0, r4
	bl _ZNSt3__110error_codeC2B8nn200100IN9statusbar11BufferErrorETnNS_9enable_ifIXsr18is_error_code_enumIT_EE5valueEiE4typeELi0EEES5_
	ldc r0, 0
	bu .LBB12_3
.LBB12_2:
	ldw r1, r5[2]
	ldc r3, 44
	mov r0, r2
	mov r2, r3
	bl memcpy
	ldw r0, r5[3]
	ldaw r0, r0[-11]
	ldw r1, r5[2]
	ldaw r1, r1[11]
	stw r1, r5[2]
	stw r0, r5[3]
	mkmsk r0, 1
.LBB12_3:
	ldc r1, 8
	st8 r0, r4[r1]
	ldw r5, sp[1]
	ldw r4, sp[2]
	retsp 4
	.cc_bottom _ZN9statusbar18BufferDeserializer5parseIN4padl3ptp16TimestampMessageEQaaaasr3stdE23is_trivially_copyable_vIT_Entsr6traitsE18SerializableStructIS5_Entsr6traitsE7StdSpanIS5_EEENSt3__18expectedIvNS6_10error_codeEEEPS5_.function
.Lfunc_end12:
	.size	_ZN9statusbar18BufferDeserializer5parseIN4padl3ptp16TimestampMessageEQaaaasr3stdE23is_trivially_copyable_vIT_Entsr6traitsE18SerializableStructIS5_Entsr6traitsE7StdSpanIS5_EEENSt3__18expectedIvNS6_10error_codeEEEPS5_, .Lfunc_end12-_ZN9statusbar18BufferDeserializer5parseIN4padl3ptp16TimestampMessageEQaaaasr3stdE23is_trivially_copyable_vIT_Entsr6traitsE18SerializableStructIS5_Entsr6traitsE7StdSpanIS5_EEENSt3__18expectedIvNS6_10error_codeEEEPS5_

	.weak	_ZN9statusbar25BufferDeserializerBuilder5parseIN4padl3ptp16DelayRespMessageEQaaaasr3stdE23is_trivially_copyable_vIT_Entsr6traitsE18SerializableStructIS5_Entsr6traitsE7StdSpanIS5_EEERS0_PS5_
	.p2align	1
	.type	_ZN9statusbar25BufferDeserializerBuilder5parseIN4padl3ptp16DelayRespMessageEQaaaasr3stdE23is_trivially_copyable_vIT_Entsr6traitsE18SerializableStructIS5_Entsr6traitsE7StdSpanIS5_EEERS0_PS5_,@function
	.cc_top _ZN9statusbar25BufferDeserializerBuilder5parseIN4padl3ptp16DelayRespMessageEQaaaasr3stdE23is_trivially_copyable_vIT_Entsr6traitsE18SerializableStructIS5_Entsr6traitsE7StdSpanIS5_EEERS0_PS5_.function,_ZN9statusbar25BufferDeserializerBuilder5parseIN4padl3ptp16DelayRespMessageEQaaaasr3stdE23is_trivially_copyable_vIT_Entsr6traitsE18SerializableStructIS5_Entsr6traitsE7StdSpanIS5_EEERS0_PS5_
	.p2align 2
_ZN9statusbar25BufferDeserializerBuilder5parseIN4padl3ptp16DelayRespMessageEQaaaasr3stdE23is_trivially_copyable_vIT_Entsr6traitsE18SerializableStructIS5_Entsr6traitsE7StdSpanIS5_EEERS0_PS5_:
	ENTSP_lu6 6
	stw r4, sp[5]
	stw r5, sp[4]
	mov r2, r1
	mov r4, r0
	ldw r0, r4[4]
	bt r0, .LBB13_3
	ldaw r5, sp[1]
	mov r0, r5
	mov r1, r4
	bl _ZN9statusbar18BufferDeserializer5parseIN4padl3ptp16DelayRespMessageEQaaaasr3stdE23is_trivially_copyable_vIT_Entsr6traitsE18SerializableStructIS5_Entsr6traitsE7StdSpanIS5_EEENSt3__18expectedIvNS6_10error_codeEEEPS5_
	ldc r0, 8
	ld8u r0, r5[r0]
	bt r0, .LBB13_3
	ldw r0, sp[1]
	ldw r1, sp[2]
	stw r1, r4[5]
	stw r0, r4[4]
.LBB13_3:
	mov r0, r4
	ldw r5, sp[4]
	ldw r4, sp[5]
	retsp 6
	.cc_bottom _ZN9statusbar25BufferDeserializerBuilder5parseIN4padl3ptp16DelayRespMessageEQaaaasr3stdE23is_trivially_copyable_vIT_Entsr6traitsE18SerializableStructIS5_Entsr6traitsE7StdSpanIS5_EEERS0_PS5_.function
.Lfunc_end13:
	.size	_ZN9statusbar25BufferDeserializerBuilder5parseIN4padl3ptp16DelayRespMessageEQaaaasr3stdE23is_trivially_copyable_vIT_Entsr6traitsE18SerializableStructIS5_Entsr6traitsE7StdSpanIS5_EEERS0_PS5_, .Lfunc_end13-_ZN9statusbar25BufferDeserializerBuilder5parseIN4padl3ptp16DelayRespMessageEQaaaasr3stdE23is_trivially_copyable_vIT_Entsr6traitsE18SerializableStructIS5_Entsr6traitsE7StdSpanIS5_EEERS0_PS5_

	.section	.cp.rodata.cst4,"aMc",@progbits,4
	.p2align	2
.LCPI14_0:
	.long	4294967242
	.text
	.weak	_ZN9statusbar18BufferDeserializer5parseIN4padl3ptp16DelayRespMessageEQaaaasr3stdE23is_trivially_copyable_vIT_Entsr6traitsE18SerializableStructIS5_Entsr6traitsE7StdSpanIS5_EEENSt3__18expectedIvNS6_10error_codeEEEPS5_
	.p2align	1
	.type	_ZN9statusbar18BufferDeserializer5parseIN4padl3ptp16DelayRespMessageEQaaaasr3stdE23is_trivially_copyable_vIT_Entsr6traitsE18SerializableStructIS5_Entsr6traitsE7StdSpanIS5_EEENSt3__18expectedIvNS6_10error_codeEEEPS5_,@function
	.cc_top _ZN9statusbar18BufferDeserializer5parseIN4padl3ptp16DelayRespMessageEQaaaasr3stdE23is_trivially_copyable_vIT_Entsr6traitsE18SerializableStructIS5_Entsr6traitsE7StdSpanIS5_EEENSt3__18expectedIvNS6_10error_codeEEEPS5_.function,_ZN9statusbar18BufferDeserializer5parseIN4padl3ptp16DelayRespMessageEQaaaasr3stdE23is_trivially_copyable_vIT_Entsr6traitsE18SerializableStructIS5_Entsr6traitsE7StdSpanIS5_EEENSt3__18expectedIvNS6_10error_codeEEEPS5_
	.p2align 2
_ZN9statusbar18BufferDeserializer5parseIN4padl3ptp16DelayRespMessageEQaaaasr3stdE23is_trivially_copyable_vIT_Entsr6traitsE18SerializableStructIS5_Entsr6traitsE7StdSpanIS5_EEENSt3__18expectedIvNS6_10error_codeEEEPS5_:
	ENTSP_lu6 4
	stw r4, sp[3]
	stw r5, sp[2]
	stw r6, sp[1]
	mov r5, r1
	mov r4, r0
	ldw r0, r5[3]
	ldc r1, 53
	lsu r0, r1, r0
	bt r0, .LBB14_2
	mkmsk r1, 2
	mov r0, r4
	bl _ZNSt3__110error_codeC2B8nn200100IN9statusbar11BufferErrorETnNS_9enable_ifIXsr18is_error_code_enumIT_EE5valueEiE4typeELi0EEES5_
	ldc r0, 0
	bu .LBB14_3
.LBB14_2:
	ldw r1, r5[2]
	ldc r6, 54
	mov r0, r2
	mov r2, r6
	bl memcpy
	ldw r0, r5[3]
	ldw r1, cp[.LCPI14_0]
	add r0, r0, r1
	ldw r1, r5[2]
	add r1, r1, r6
	stw r1, r5[2]
	stw r0, r5[3]
	mkmsk r0, 1
.LBB14_3:
	ldc r1, 8
	st8 r0, r4[r1]
	ldw r6, sp[1]
	ldw r5, sp[2]
	ldw r4, sp[3]
	retsp 4
	.cc_bottom _ZN9statusbar18BufferDeserializer5parseIN4padl3ptp16DelayRespMessageEQaaaasr3stdE23is_trivially_copyable_vIT_Entsr6traitsE18SerializableStructIS5_Entsr6traitsE7StdSpanIS5_EEENSt3__18expectedIvNS6_10error_codeEEEPS5_.function
.Lfunc_end14:
	.size	_ZN9statusbar18BufferDeserializer5parseIN4padl3ptp16DelayRespMessageEQaaaasr3stdE23is_trivially_copyable_vIT_Entsr6traitsE18SerializableStructIS5_Entsr6traitsE7StdSpanIS5_EEENSt3__18expectedIvNS6_10error_codeEEEPS5_, .Lfunc_end14-_ZN9statusbar18BufferDeserializer5parseIN4padl3ptp16DelayRespMessageEQaaaasr3stdE23is_trivially_copyable_vIT_Entsr6traitsE18SerializableStructIS5_Entsr6traitsE7StdSpanIS5_EEENSt3__18expectedIvNS6_10error_codeEEEPS5_

	.weak	_ZN9statusbar25BufferDeserializerBuilder5parseIN4padl3ptp15AnnounceMessageEQaaaasr3stdE23is_trivially_copyable_vIT_Entsr6traitsE18SerializableStructIS5_Entsr6traitsE7StdSpanIS5_EEERS0_PS5_
	.p2align	1
	.type	_ZN9statusbar25BufferDeserializerBuilder5parseIN4padl3ptp15AnnounceMessageEQaaaasr3stdE23is_trivially_copyable_vIT_Entsr6traitsE18SerializableStructIS5_Entsr6traitsE7StdSpanIS5_EEERS0_PS5_,@function
	.cc_top _ZN9statusbar25BufferDeserializerBuilder5parseIN4padl3ptp15AnnounceMessageEQaaaasr3stdE23is_trivially_copyable_vIT_Entsr6traitsE18SerializableStructIS5_Entsr6traitsE7StdSpanIS5_EEERS0_PS5_.function,_ZN9statusbar25BufferDeserializerBuilder5parseIN4padl3ptp15AnnounceMessageEQaaaasr3stdE23is_trivially_copyable_vIT_Entsr6traitsE18SerializableStructIS5_Entsr6traitsE7StdSpanIS5_EEERS0_PS5_
	.p2align 2
_ZN9statusbar25BufferDeserializerBuilder5parseIN4padl3ptp15AnnounceMessageEQaaaasr3stdE23is_trivially_copyable_vIT_Entsr6traitsE18SerializableStructIS5_Entsr6traitsE7StdSpanIS5_EEERS0_PS5_:
	ENTSP_lu6 6
	stw r4, sp[5]
	stw r5, sp[4]
	mov r2, r1
	mov r4, r0
	ldw r0, r4[4]
	bt r0, .LBB15_3
	ldaw r5, sp[1]
	mov r0, r5
	mov r1, r4
	bl _ZN9statusbar18BufferDeserializer5parseIN4padl3ptp15AnnounceMessageEQaaaasr3stdE23is_trivially_copyable_vIT_Entsr6traitsE18SerializableStructIS5_Entsr6traitsE7StdSpanIS5_EEENSt3__18expectedIvNS6_10error_codeEEEPS5_
	ldc r0, 8
	ld8u r0, r5[r0]
	bt r0, .LBB15_3
	ldw r0, sp[1]
	ldw r1, sp[2]
	stw r1, r4[5]
	stw r0, r4[4]
.LBB15_3:
	mov r0, r4
	ldw r5, sp[4]
	ldw r4, sp[5]
	retsp 6
	.cc_bottom _ZN9statusbar25BufferDeserializerBuilder5parseIN4padl3ptp15AnnounceMessageEQaaaasr3stdE23is_trivially_copyable_vIT_Entsr6traitsE18SerializableStructIS5_Entsr6traitsE7StdSpanIS5_EEERS0_PS5_.function
.Lfunc_end15:
	.size	_ZN9statusbar25BufferDeserializerBuilder5parseIN4padl3ptp15AnnounceMessageEQaaaasr3stdE23is_trivially_copyable_vIT_Entsr6traitsE18SerializableStructIS5_Entsr6traitsE7StdSpanIS5_EEERS0_PS5_, .Lfunc_end15-_ZN9statusbar25BufferDeserializerBuilder5parseIN4padl3ptp15AnnounceMessageEQaaaasr3stdE23is_trivially_copyable_vIT_Entsr6traitsE18SerializableStructIS5_Entsr6traitsE7StdSpanIS5_EEERS0_PS5_

	.section	.cp.rodata.cst4,"aMc",@progbits,4
	.p2align	2
.LCPI16_0:
	.long	4294967232
	.text
	.weak	_ZN9statusbar18BufferDeserializer5parseIN4padl3ptp15AnnounceMessageEQaaaasr3stdE23is_trivially_copyable_vIT_Entsr6traitsE18SerializableStructIS5_Entsr6traitsE7StdSpanIS5_EEENSt3__18expectedIvNS6_10error_codeEEEPS5_
	.p2align	1
	.type	_ZN9statusbar18BufferDeserializer5parseIN4padl3ptp15AnnounceMessageEQaaaasr3stdE23is_trivially_copyable_vIT_Entsr6traitsE18SerializableStructIS5_Entsr6traitsE7StdSpanIS5_EEENSt3__18expectedIvNS6_10error_codeEEEPS5_,@function
	.cc_top _ZN9statusbar18BufferDeserializer5parseIN4padl3ptp15AnnounceMessageEQaaaasr3stdE23is_trivially_copyable_vIT_Entsr6traitsE18SerializableStructIS5_Entsr6traitsE7StdSpanIS5_EEENSt3__18expectedIvNS6_10error_codeEEEPS5_.function,_ZN9statusbar18BufferDeserializer5parseIN4padl3ptp15AnnounceMessageEQaaaasr3stdE23is_trivially_copyable_vIT_Entsr6traitsE18SerializableStructIS5_Entsr6traitsE7StdSpanIS5_EEENSt3__18expectedIvNS6_10error_codeEEEPS5_
	.p2align 2
_ZN9statusbar18BufferDeserializer5parseIN4padl3ptp15AnnounceMessageEQaaaasr3stdE23is_trivially_copyable_vIT_Entsr6traitsE18SerializableStructIS5_Entsr6traitsE7StdSpanIS5_EEENSt3__18expectedIvNS6_10error_codeEEEPS5_:
	ENTSP_lu6 4
	stw r4, sp[3]
	stw r5, sp[2]
	stw r6, sp[1]
	mov r5, r1
	mov r4, r0
	ldw r0, r5[3]
	mkmsk r1, 6
	lsu r0, r1, r0
	bt r0, .LBB16_2
	mkmsk r1, 2
	mov r0, r4
	bl _ZNSt3__110error_codeC2B8nn200100IN9statusbar11BufferErrorETnNS_9enable_ifIXsr18is_error_code_enumIT_EE5valueEiE4typeELi0EEES5_
	ldc r0, 0
	bu .LBB16_3
.LBB16_2:
	ldw r1, r5[2]
	ldc r6, 64
	mov r0, r2
	mov r2, r6
	bl memcpy
	ldw r0, r5[3]
	ldw r1, cp[.LCPI16_0]
	add r0, r0, r1
	ldw r1, r5[2]
	add r1, r1, r6
	stw r1, r5[2]
	stw r0, r5[3]
	mkmsk r0, 1
.LBB16_3:
	ldc r1, 8
	st8 r0, r4[r1]
	ldw r6, sp[1]
	ldw r5, sp[2]
	ldw r4, sp[3]
	retsp 4
	.cc_bottom _ZN9statusbar18BufferDeserializer5parseIN4padl3ptp15AnnounceMessageEQaaaasr3stdE23is_trivially_copyable_vIT_Entsr6traitsE18SerializableStructIS5_Entsr6traitsE7StdSpanIS5_EEENSt3__18expectedIvNS6_10error_codeEEEPS5_.function
.Lfunc_end16:
	.size	_ZN9statusbar18BufferDeserializer5parseIN4padl3ptp15AnnounceMessageEQaaaasr3stdE23is_trivially_copyable_vIT_Entsr6traitsE18SerializableStructIS5_Entsr6traitsE7StdSpanIS5_EEENSt3__18expectedIvNS6_10error_codeEEEPS5_, .Lfunc_end16-_ZN9statusbar18BufferDeserializer5parseIN4padl3ptp15AnnounceMessageEQaaaasr3stdE23is_trivially_copyable_vIT_Entsr6traitsE18SerializableStructIS5_Entsr6traitsE7StdSpanIS5_EEENSt3__18expectedIvNS6_10error_codeEEEPS5_

	.section	.cp.rodata,"ac",@progbits
	.cc_top .Lswitch.table._ZN4padl3ptp11make_headerENS0_11MessageTypeEhRKNS0_12PortIdentityEt.data,.Lswitch.table._ZN4padl3ptp11make_headerENS0_11MessageTypeEhRKNS0_12PortIdentityEt
	.p2align	2
	.type	.Lswitch.table._ZN4padl3ptp11make_headerENS0_11MessageTypeEhRKNS0_12PortIdentityEt,@object
	.size	.Lswitch.table._ZN4padl3ptp11make_headerENS0_11MessageTypeEhRKNS0_12PortIdentityEt, 10
.Lswitch.table._ZN4padl3ptp11make_headerENS0_11MessageTypeEhRKNS0_12PortIdentityEt:
	.ascii	"\000\001\005\005\005\005\005\005\002\003"
	.cc_bottom .Lswitch.table._ZN4padl3ptp11make_headerENS0_11MessageTypeEhRKNS0_12PortIdentityEt.data
	.globl	_ZN4padl3ptp12parse_headerENSt3__14spanIKhLj4294967295EEE.nstackwords
	.weak	_ZN4padl3ptp12parse_headerENSt3__14spanIKhLj4294967295EEE.nstackwords
	.set	_ZN4padl3ptp12parse_headerENSt3__14spanIKhLj4294967295EEE.nstackwords,((_ZN9statusbar25BufferDeserializerBuilder5parseIN4padl3ptp13MessageHeaderEQaaaasr3stdE23is_trivially_copyable_vIT_Entsr6traitsE18SerializableStructIS5_Entsr6traitsE7StdSpanIS5_EEERS0_PS5_.nstackwords $M _ZNSt3__115system_categoryEv.nstackwords $M memcpy.nstackwords $M memset.nstackwords) + 24)
	.globl	_ZN4padl3ptp12parse_headerENSt3__14spanIKhLj4294967295EEE.maxcores
	.weak	_ZN4padl3ptp12parse_headerENSt3__14spanIKhLj4294967295EEE.maxcores
	.set	_ZN4padl3ptp12parse_headerENSt3__14spanIKhLj4294967295EEE.maxcores,_ZN9statusbar25BufferDeserializerBuilder5parseIN4padl3ptp13MessageHeaderEQaaaasr3stdE23is_trivially_copyable_vIT_Entsr6traitsE18SerializableStructIS5_Entsr6traitsE7StdSpanIS5_EEERS0_PS5_.maxcores $M _ZNSt3__115system_categoryEv.maxcores $M memcpy.maxcores $M memset.maxcores $M 1
	.globl	_ZN4padl3ptp12parse_headerENSt3__14spanIKhLj4294967295EEE.maxtimers
	.weak	_ZN4padl3ptp12parse_headerENSt3__14spanIKhLj4294967295EEE.maxtimers
	.set	_ZN4padl3ptp12parse_headerENSt3__14spanIKhLj4294967295EEE.maxtimers,_ZN9statusbar25BufferDeserializerBuilder5parseIN4padl3ptp13MessageHeaderEQaaaasr3stdE23is_trivially_copyable_vIT_Entsr6traitsE18SerializableStructIS5_Entsr6traitsE7StdSpanIS5_EEERS0_PS5_.maxtimers $M _ZNSt3__115system_categoryEv.maxtimers $M memcpy.maxtimers $M memset.maxtimers $M 0
	.globl	_ZN4padl3ptp12parse_headerENSt3__14spanIKhLj4294967295EEE.maxchanends
	.weak	_ZN4padl3ptp12parse_headerENSt3__14spanIKhLj4294967295EEE.maxchanends
	.set	_ZN4padl3ptp12parse_headerENSt3__14spanIKhLj4294967295EEE.maxchanends,_ZN9statusbar25BufferDeserializerBuilder5parseIN4padl3ptp13MessageHeaderEQaaaasr3stdE23is_trivially_copyable_vIT_Entsr6traitsE18SerializableStructIS5_Entsr6traitsE7StdSpanIS5_EEERS0_PS5_.maxchanends $M _ZNSt3__115system_categoryEv.maxchanends $M memcpy.maxchanends $M memset.maxchanends $M 0
	.globl	_ZN9statusbar25BufferDeserializerBuilder5parseIN4padl3ptp13MessageHeaderEQaaaasr3stdE23is_trivially_copyable_vIT_Entsr6traitsE18SerializableStructIS5_Entsr6traitsE7StdSpanIS5_EEERS0_PS5_.nstackwords
	.weak	_ZN9statusbar25BufferDeserializerBuilder5parseIN4padl3ptp13MessageHeaderEQaaaasr3stdE23is_trivially_copyable_vIT_Entsr6traitsE18SerializableStructIS5_Entsr6traitsE7StdSpanIS5_EEERS0_PS5_.nstackwords
	.set	_ZN9statusbar25BufferDeserializerBuilder5parseIN4padl3ptp13MessageHeaderEQaaaasr3stdE23is_trivially_copyable_vIT_Entsr6traitsE18SerializableStructIS5_Entsr6traitsE7StdSpanIS5_EEERS0_PS5_.nstackwords,((_ZN9statusbar18BufferDeserializer5parseIN4padl3ptp13MessageHeaderEQaaaasr3stdE23is_trivially_copyable_vIT_Entsr6traitsE18SerializableStructIS5_Entsr6traitsE7StdSpanIS5_EEENSt3__18expectedIvNS6_10error_codeEEEPS5_.nstackwords) + 6)
	.globl	_ZN9statusbar25BufferDeserializerBuilder5parseIN4padl3ptp13MessageHeaderEQaaaasr3stdE23is_trivially_copyable_vIT_Entsr6traitsE18SerializableStructIS5_Entsr6traitsE7StdSpanIS5_EEERS0_PS5_.maxcores
	.weak	_ZN9statusbar25BufferDeserializerBuilder5parseIN4padl3ptp13MessageHeaderEQaaaasr3stdE23is_trivially_copyable_vIT_Entsr6traitsE18SerializableStructIS5_Entsr6traitsE7StdSpanIS5_EEERS0_PS5_.maxcores
	.set	_ZN9statusbar25BufferDeserializerBuilder5parseIN4padl3ptp13MessageHeaderEQaaaasr3stdE23is_trivially_copyable_vIT_Entsr6traitsE18SerializableStructIS5_Entsr6traitsE7StdSpanIS5_EEERS0_PS5_.maxcores,_ZN9statusbar18BufferDeserializer5parseIN4padl3ptp13MessageHeaderEQaaaasr3stdE23is_trivially_copyable_vIT_Entsr6traitsE18SerializableStructIS5_Entsr6traitsE7StdSpanIS5_EEENSt3__18expectedIvNS6_10error_codeEEEPS5_.maxcores $M 1
	.globl	_ZN9statusbar25BufferDeserializerBuilder5parseIN4padl3ptp13MessageHeaderEQaaaasr3stdE23is_trivially_copyable_vIT_Entsr6traitsE18SerializableStructIS5_Entsr6traitsE7StdSpanIS5_EEERS0_PS5_.maxtimers
	.weak	_ZN9statusbar25BufferDeserializerBuilder5parseIN4padl3ptp13MessageHeaderEQaaaasr3stdE23is_trivially_copyable_vIT_Entsr6traitsE18SerializableStructIS5_Entsr6traitsE7StdSpanIS5_EEERS0_PS5_.maxtimers
	.set	_ZN9statusbar25BufferDeserializerBuilder5parseIN4padl3ptp13MessageHeaderEQaaaasr3stdE23is_trivially_copyable_vIT_Entsr6traitsE18SerializableStructIS5_Entsr6traitsE7StdSpanIS5_EEERS0_PS5_.maxtimers,_ZN9statusbar18BufferDeserializer5parseIN4padl3ptp13MessageHeaderEQaaaasr3stdE23is_trivially_copyable_vIT_Entsr6traitsE18SerializableStructIS5_Entsr6traitsE7StdSpanIS5_EEENSt3__18expectedIvNS6_10error_codeEEEPS5_.maxtimers $M 0
	.globl	_ZN9statusbar25BufferDeserializerBuilder5parseIN4padl3ptp13MessageHeaderEQaaaasr3stdE23is_trivially_copyable_vIT_Entsr6traitsE18SerializableStructIS5_Entsr6traitsE7StdSpanIS5_EEERS0_PS5_.maxchanends
	.weak	_ZN9statusbar25BufferDeserializerBuilder5parseIN4padl3ptp13MessageHeaderEQaaaasr3stdE23is_trivially_copyable_vIT_Entsr6traitsE18SerializableStructIS5_Entsr6traitsE7StdSpanIS5_EEERS0_PS5_.maxchanends
	.set	_ZN9statusbar25BufferDeserializerBuilder5parseIN4padl3ptp13MessageHeaderEQaaaasr3stdE23is_trivially_copyable_vIT_Entsr6traitsE18SerializableStructIS5_Entsr6traitsE7StdSpanIS5_EEERS0_PS5_.maxchanends,_ZN9statusbar18BufferDeserializer5parseIN4padl3ptp13MessageHeaderEQaaaasr3stdE23is_trivially_copyable_vIT_Entsr6traitsE18SerializableStructIS5_Entsr6traitsE7StdSpanIS5_EEENSt3__18expectedIvNS6_10error_codeEEEPS5_.maxchanends $M 0
	.globl	_ZN4padl3ptp23parse_timestamp_messageENSt3__14spanIKhLj4294967295EEE.nstackwords
	.weak	_ZN4padl3ptp23parse_timestamp_messageENSt3__14spanIKhLj4294967295EEE.nstackwords
	.set	_ZN4padl3ptp23parse_timestamp_messageENSt3__14spanIKhLj4294967295EEE.nstackwords,((_ZN9statusbar25BufferDeserializerBuilder5parseIN4padl3ptp16TimestampMessageEQaaaasr3stdE23is_trivially_copyable_vIT_Entsr6traitsE18SerializableStructIS5_Entsr6traitsE7StdSpanIS5_EEERS0_PS5_.nstackwords $M _ZNSt3__115system_categoryEv.nstackwords $M memcpy.nstackwords $M memset.nstackwords) + 26)
	.globl	_ZN4padl3ptp23parse_timestamp_messageENSt3__14spanIKhLj4294967295EEE.maxcores
	.weak	_ZN4padl3ptp23parse_timestamp_messageENSt3__14spanIKhLj4294967295EEE.maxcores
	.set	_ZN4padl3ptp23parse_timestamp_messageENSt3__14spanIKhLj4294967295EEE.maxcores,_ZN9statusbar25BufferDeserializerBuilder5parseIN4padl3ptp16TimestampMessageEQaaaasr3stdE23is_trivially_copyable_vIT_Entsr6traitsE18SerializableStructIS5_Entsr6traitsE7StdSpanIS5_EEERS0_PS5_.maxcores $M _ZNSt3__115system_categoryEv.maxcores $M memcpy.maxcores $M memset.maxcores $M 1
	.globl	_ZN4padl3ptp23parse_timestamp_messageENSt3__14spanIKhLj4294967295EEE.maxtimers
	.weak	_ZN4padl3ptp23parse_timestamp_messageENSt3__14spanIKhLj4294967295EEE.maxtimers
	.set	_ZN4padl3ptp23parse_timestamp_messageENSt3__14spanIKhLj4294967295EEE.maxtimers,_ZN9statusbar25BufferDeserializerBuilder5parseIN4padl3ptp16TimestampMessageEQaaaasr3stdE23is_trivially_copyable_vIT_Entsr6traitsE18SerializableStructIS5_Entsr6traitsE7StdSpanIS5_EEERS0_PS5_.maxtimers $M _ZNSt3__115system_categoryEv.maxtimers $M memcpy.maxtimers $M memset.maxtimers $M 0
	.globl	_ZN4padl3ptp23parse_timestamp_messageENSt3__14spanIKhLj4294967295EEE.maxchanends
	.weak	_ZN4padl3ptp23parse_timestamp_messageENSt3__14spanIKhLj4294967295EEE.maxchanends
	.set	_ZN4padl3ptp23parse_timestamp_messageENSt3__14spanIKhLj4294967295EEE.maxchanends,_ZN9statusbar25BufferDeserializerBuilder5parseIN4padl3ptp16TimestampMessageEQaaaasr3stdE23is_trivially_copyable_vIT_Entsr6traitsE18SerializableStructIS5_Entsr6traitsE7StdSpanIS5_EEERS0_PS5_.maxchanends $M _ZNSt3__115system_categoryEv.maxchanends $M memcpy.maxchanends $M memset.maxchanends $M 0
	.globl	_ZN4padl3ptp16parse_delay_respENSt3__14spanIKhLj4294967295EEE.nstackwords
	.weak	_ZN4padl3ptp16parse_delay_respENSt3__14spanIKhLj4294967295EEE.nstackwords
	.set	_ZN4padl3ptp16parse_delay_respENSt3__14spanIKhLj4294967295EEE.nstackwords,((_ZN9statusbar25BufferDeserializerBuilder5parseIN4padl3ptp16DelayRespMessageEQaaaasr3stdE23is_trivially_copyable_vIT_Entsr6traitsE18SerializableStructIS5_Entsr6traitsE7StdSpanIS5_EEERS0_PS5_.nstackwords $M _ZNSt3__115system_categoryEv.nstackwords $M memcpy.nstackwords $M memset.nstackwords) + 30)
	.globl	_ZN4padl3ptp16parse_delay_respENSt3__14spanIKhLj4294967295EEE.maxcores
	.weak	_ZN4padl3ptp16parse_delay_respENSt3__14spanIKhLj4294967295EEE.maxcores
	.set	_ZN4padl3ptp16parse_delay_respENSt3__14spanIKhLj4294967295EEE.maxcores,_ZN9statusbar25BufferDeserializerBuilder5parseIN4padl3ptp16DelayRespMessageEQaaaasr3stdE23is_trivially_copyable_vIT_Entsr6traitsE18SerializableStructIS5_Entsr6traitsE7StdSpanIS5_EEERS0_PS5_.maxcores $M _ZNSt3__115system_categoryEv.maxcores $M memcpy.maxcores $M memset.maxcores $M 1
	.globl	_ZN4padl3ptp16parse_delay_respENSt3__14spanIKhLj4294967295EEE.maxtimers
	.weak	_ZN4padl3ptp16parse_delay_respENSt3__14spanIKhLj4294967295EEE.maxtimers
	.set	_ZN4padl3ptp16parse_delay_respENSt3__14spanIKhLj4294967295EEE.maxtimers,_ZN9statusbar25BufferDeserializerBuilder5parseIN4padl3ptp16DelayRespMessageEQaaaasr3stdE23is_trivially_copyable_vIT_Entsr6traitsE18SerializableStructIS5_Entsr6traitsE7StdSpanIS5_EEERS0_PS5_.maxtimers $M _ZNSt3__115system_categoryEv.maxtimers $M memcpy.maxtimers $M memset.maxtimers $M 0
	.globl	_ZN4padl3ptp16parse_delay_respENSt3__14spanIKhLj4294967295EEE.maxchanends
	.weak	_ZN4padl3ptp16parse_delay_respENSt3__14spanIKhLj4294967295EEE.maxchanends
	.set	_ZN4padl3ptp16parse_delay_respENSt3__14spanIKhLj4294967295EEE.maxchanends,_ZN9statusbar25BufferDeserializerBuilder5parseIN4padl3ptp16DelayRespMessageEQaaaasr3stdE23is_trivially_copyable_vIT_Entsr6traitsE18SerializableStructIS5_Entsr6traitsE7StdSpanIS5_EEERS0_PS5_.maxchanends $M _ZNSt3__115system_categoryEv.maxchanends $M memcpy.maxchanends $M memset.maxchanends $M 0
	.globl	_ZN4padl3ptp14parse_announceENSt3__14spanIKhLj4294967295EEE.nstackwords
	.weak	_ZN4padl3ptp14parse_announceENSt3__14spanIKhLj4294967295EEE.nstackwords
	.set	_ZN4padl3ptp14parse_announceENSt3__14spanIKhLj4294967295EEE.nstackwords,((_ZN9statusbar25BufferDeserializerBuilder5parseIN4padl3ptp15AnnounceMessageEQaaaasr3stdE23is_trivially_copyable_vIT_Entsr6traitsE18SerializableStructIS5_Entsr6traitsE7StdSpanIS5_EEERS0_PS5_.nstackwords $M _ZNSt3__115system_categoryEv.nstackwords $M memcpy.nstackwords $M memset.nstackwords) + 32)
	.globl	_ZN4padl3ptp14parse_announceENSt3__14spanIKhLj4294967295EEE.maxcores
	.weak	_ZN4padl3ptp14parse_announceENSt3__14spanIKhLj4294967295EEE.maxcores
	.set	_ZN4padl3ptp14parse_announceENSt3__14spanIKhLj4294967295EEE.maxcores,_ZN9statusbar25BufferDeserializerBuilder5parseIN4padl3ptp15AnnounceMessageEQaaaasr3stdE23is_trivially_copyable_vIT_Entsr6traitsE18SerializableStructIS5_Entsr6traitsE7StdSpanIS5_EEERS0_PS5_.maxcores $M _ZNSt3__115system_categoryEv.maxcores $M memcpy.maxcores $M memset.maxcores $M 1
	.globl	_ZN4padl3ptp14parse_announceENSt3__14spanIKhLj4294967295EEE.maxtimers
	.weak	_ZN4padl3ptp14parse_announceENSt3__14spanIKhLj4294967295EEE.maxtimers
	.set	_ZN4padl3ptp14parse_announceENSt3__14spanIKhLj4294967295EEE.maxtimers,_ZN9statusbar25BufferDeserializerBuilder5parseIN4padl3ptp15AnnounceMessageEQaaaasr3stdE23is_trivially_copyable_vIT_Entsr6traitsE18SerializableStructIS5_Entsr6traitsE7StdSpanIS5_EEERS0_PS5_.maxtimers $M _ZNSt3__115system_categoryEv.maxtimers $M memcpy.maxtimers $M memset.maxtimers $M 0
	.globl	_ZN4padl3ptp14parse_announceENSt3__14spanIKhLj4294967295EEE.maxchanends
	.weak	_ZN4padl3ptp14parse_announceENSt3__14spanIKhLj4294967295EEE.maxchanends
	.set	_ZN4padl3ptp14parse_announceENSt3__14spanIKhLj4294967295EEE.maxchanends,_ZN9statusbar25BufferDeserializerBuilder5parseIN4padl3ptp15AnnounceMessageEQaaaasr3stdE23is_trivially_copyable_vIT_Entsr6traitsE18SerializableStructIS5_Entsr6traitsE7StdSpanIS5_EEERS0_PS5_.maxchanends $M _ZNSt3__115system_categoryEv.maxchanends $M memcpy.maxchanends $M memset.maxchanends $M 0
	.globl	_ZN4padl3ptp14to_nanosecondsERKNS0_9TimestampE.nstackwords
	.weak	_ZN4padl3ptp14to_nanosecondsERKNS0_9TimestampE.nstackwords
	.set	_ZN4padl3ptp14to_nanosecondsERKNS0_9TimestampE.nstackwords,((__misaligned_load.nstackwords) + 8)
	.globl	_ZN4padl3ptp14to_nanosecondsERKNS0_9TimestampE.maxcores
	.weak	_ZN4padl3ptp14to_nanosecondsERKNS0_9TimestampE.maxcores
	.set	_ZN4padl3ptp14to_nanosecondsERKNS0_9TimestampE.maxcores,__misaligned_load.maxcores $M 1
	.globl	_ZN4padl3ptp14to_nanosecondsERKNS0_9TimestampE.maxtimers
	.weak	_ZN4padl3ptp14to_nanosecondsERKNS0_9TimestampE.maxtimers
	.set	_ZN4padl3ptp14to_nanosecondsERKNS0_9TimestampE.maxtimers,__misaligned_load.maxtimers $M 0
	.globl	_ZN4padl3ptp14to_nanosecondsERKNS0_9TimestampE.maxchanends
	.weak	_ZN4padl3ptp14to_nanosecondsERKNS0_9TimestampE.maxchanends
	.set	_ZN4padl3ptp14to_nanosecondsERKNS0_9TimestampE.maxchanends,__misaligned_load.maxchanends $M 0
	.globl	_ZN4padl3ptp12to_timestampEx.nstackwords
	.weak	_ZN4padl3ptp12to_timestampEx.nstackwords
	.set	_ZN4padl3ptp12to_timestampEx.nstackwords,((__misaligned_store.nstackwords $M __udivdi3.nstackwords) + 6)
	.globl	_ZN4padl3ptp12to_timestampEx.maxcores
	.weak	_ZN4padl3ptp12to_timestampEx.maxcores
	.set	_ZN4padl3ptp12to_timestampEx.maxcores,__misaligned_store.maxcores $M __udivdi3.maxcores $M 1
	.globl	_ZN4padl3ptp12to_timestampEx.maxtimers
	.weak	_ZN4padl3ptp12to_timestampEx.maxtimers
	.set	_ZN4padl3ptp12to_timestampEx.maxtimers,__misaligned_store.maxtimers $M __udivdi3.maxtimers $M 0
	.globl	_ZN4padl3ptp12to_timestampEx.maxchanends
	.weak	_ZN4padl3ptp12to_timestampEx.maxchanends
	.set	_ZN4padl3ptp12to_timestampEx.maxchanends,__misaligned_store.maxchanends $M __udivdi3.maxchanends $M 0
	.globl	_ZN4padl3ptp11make_headerENS0_11MessageTypeEhRKNS0_12PortIdentityEt.nstackwords
	.weak	_ZN4padl3ptp11make_headerENS0_11MessageTypeEhRKNS0_12PortIdentityEt.nstackwords
	.set	_ZN4padl3ptp11make_headerENS0_11MessageTypeEhRKNS0_12PortIdentityEt.nstackwords,((memcpy.nstackwords $M memset.nstackwords) + 8)
	.globl	_ZN4padl3ptp11make_headerENS0_11MessageTypeEhRKNS0_12PortIdentityEt.maxcores
	.weak	_ZN4padl3ptp11make_headerENS0_11MessageTypeEhRKNS0_12PortIdentityEt.maxcores
	.set	_ZN4padl3ptp11make_headerENS0_11MessageTypeEhRKNS0_12PortIdentityEt.maxcores,memcpy.maxcores $M memset.maxcores $M 1
	.globl	_ZN4padl3ptp11make_headerENS0_11MessageTypeEhRKNS0_12PortIdentityEt.maxtimers
	.weak	_ZN4padl3ptp11make_headerENS0_11MessageTypeEhRKNS0_12PortIdentityEt.maxtimers
	.set	_ZN4padl3ptp11make_headerENS0_11MessageTypeEhRKNS0_12PortIdentityEt.maxtimers,memcpy.maxtimers $M memset.maxtimers $M 0
	.globl	_ZN4padl3ptp11make_headerENS0_11MessageTypeEhRKNS0_12PortIdentityEt.maxchanends
	.weak	_ZN4padl3ptp11make_headerENS0_11MessageTypeEhRKNS0_12PortIdentityEt.maxchanends
	.set	_ZN4padl3ptp11make_headerENS0_11MessageTypeEhRKNS0_12PortIdentityEt.maxchanends,memcpy.maxchanends $M memset.maxchanends $M 0
	.globl	_ZN4padl3ptp19make_clock_identityERKNSt3__15arrayIhLj6EEE.nstackwords
	.weak	_ZN4padl3ptp19make_clock_identityERKNSt3__15arrayIhLj6EEE.nstackwords
	.set	_ZN4padl3ptp19make_clock_identityERKNSt3__15arrayIhLj6EEE.nstackwords,0
	.globl	_ZN4padl3ptp19make_clock_identityERKNSt3__15arrayIhLj6EEE.maxcores
	.weak	_ZN4padl3ptp19make_clock_identityERKNSt3__15arrayIhLj6EEE.maxcores
	.set	_ZN4padl3ptp19make_clock_identityERKNSt3__15arrayIhLj6EEE.maxcores,1
	.globl	_ZN4padl3ptp19make_clock_identityERKNSt3__15arrayIhLj6EEE.maxtimers
	.weak	_ZN4padl3ptp19make_clock_identityERKNSt3__15arrayIhLj6EEE.maxtimers
	.set	_ZN4padl3ptp19make_clock_identityERKNSt3__15arrayIhLj6EEE.maxtimers,0
	.globl	_ZN4padl3ptp19make_clock_identityERKNSt3__15arrayIhLj6EEE.maxchanends
	.weak	_ZN4padl3ptp19make_clock_identityERKNSt3__15arrayIhLj6EEE.maxchanends
	.set	_ZN4padl3ptp19make_clock_identityERKNSt3__15arrayIhLj6EEE.maxchanends,0
	.globl	_ZN9statusbar18BufferDeserializer5parseIN4padl3ptp13MessageHeaderEQaaaasr3stdE23is_trivially_copyable_vIT_Entsr6traitsE18SerializableStructIS5_Entsr6traitsE7StdSpanIS5_EEENSt3__18expectedIvNS6_10error_codeEEEPS5_.nstackwords
	.weak	_ZN9statusbar18BufferDeserializer5parseIN4padl3ptp13MessageHeaderEQaaaasr3stdE23is_trivially_copyable_vIT_Entsr6traitsE18SerializableStructIS5_Entsr6traitsE7StdSpanIS5_EEENSt3__18expectedIvNS6_10error_codeEEEPS5_.nstackwords
	.set	_ZN9statusbar18BufferDeserializer5parseIN4padl3ptp13MessageHeaderEQaaaasr3stdE23is_trivially_copyable_vIT_Entsr6traitsE18SerializableStructIS5_Entsr6traitsE7StdSpanIS5_EEENSt3__18expectedIvNS6_10error_codeEEEPS5_.nstackwords,((_ZNSt3__110error_codeC2B8nn200100IN9statusbar11BufferErrorETnNS_9enable_ifIXsr18is_error_code_enumIT_EE5valueEiE4typeELi0EEES5_.nstackwords $M memcpy.nstackwords) + 4)
	.globl	_ZN9statusbar18BufferDeserializer5parseIN4padl3ptp13MessageHeaderEQaaaasr3stdE23is_trivially_copyable_vIT_Entsr6traitsE18SerializableStructIS5_Entsr6traitsE7StdSpanIS5_EEENSt3__18expectedIvNS6_10error_codeEEEPS5_.maxcores
	.weak	_ZN9statusbar18BufferDeserializer5parseIN4padl3ptp13MessageHeaderEQaaaasr3stdE23is_trivially_copyable_vIT_Entsr6traitsE18SerializableStructIS5_Entsr6traitsE7StdSpanIS5_EEENSt3__18expectedIvNS6_10error_codeEEEPS5_.maxcores
	.set	_ZN9statusbar18BufferDeserializer5parseIN4padl3ptp13MessageHeaderEQaaaasr3stdE23is_trivially_copyable_vIT_Entsr6traitsE18SerializableStructIS5_Entsr6traitsE7StdSpanIS5_EEENSt3__18expectedIvNS6_10error_codeEEEPS5_.maxcores,_ZNSt3__110error_codeC2B8nn200100IN9statusbar11BufferErrorETnNS_9enable_ifIXsr18is_error_code_enumIT_EE5valueEiE4typeELi0EEES5_.maxcores $M memcpy.maxcores $M 1
	.globl	_ZN9statusbar18BufferDeserializer5parseIN4padl3ptp13MessageHeaderEQaaaasr3stdE23is_trivially_copyable_vIT_Entsr6traitsE18SerializableStructIS5_Entsr6traitsE7StdSpanIS5_EEENSt3__18expectedIvNS6_10error_codeEEEPS5_.maxtimers
	.weak	_ZN9statusbar18BufferDeserializer5parseIN4padl3ptp13MessageHeaderEQaaaasr3stdE23is_trivially_copyable_vIT_Entsr6traitsE18SerializableStructIS5_Entsr6traitsE7StdSpanIS5_EEENSt3__18expectedIvNS6_10error_codeEEEPS5_.maxtimers
	.set	_ZN9statusbar18BufferDeserializer5parseIN4padl3ptp13MessageHeaderEQaaaasr3stdE23is_trivially_copyable_vIT_Entsr6traitsE18SerializableStructIS5_Entsr6traitsE7StdSpanIS5_EEENSt3__18expectedIvNS6_10error_codeEEEPS5_.maxtimers,_ZNSt3__110error_codeC2B8nn200100IN9statusbar11BufferErrorETnNS_9enable_ifIXsr18is_error_code_enumIT_EE5valueEiE4typeELi0EEES5_.maxtimers $M memcpy.maxtimers $M 0
	.globl	_ZN9statusbar18BufferDeserializer5parseIN4padl3ptp13MessageHeaderEQaaaasr3stdE23is_trivially_copyable_vIT_Entsr6traitsE18SerializableStructIS5_Entsr6traitsE7StdSpanIS5_EEENSt3__18expectedIvNS6_10error_codeEEEPS5_.maxchanends
	.weak	_ZN9statusbar18BufferDeserializer5parseIN4padl3ptp13MessageHeaderEQaaaasr3stdE23is_trivially_copyable_vIT_Entsr6traitsE18SerializableStructIS5_Entsr6traitsE7StdSpanIS5_EEENSt3__18expectedIvNS6_10error_codeEEEPS5_.maxchanends
	.set	_ZN9statusbar18BufferDeserializer5parseIN4padl3ptp13MessageHeaderEQaaaasr3stdE23is_trivially_copyable_vIT_Entsr6traitsE18SerializableStructIS5_Entsr6traitsE7StdSpanIS5_EEENSt3__18expectedIvNS6_10error_codeEEEPS5_.maxchanends,_ZNSt3__110error_codeC2B8nn200100IN9statusbar11BufferErrorETnNS_9enable_ifIXsr18is_error_code_enumIT_EE5valueEiE4typeELi0EEES5_.maxchanends $M memcpy.maxchanends $M 0
	.globl	_ZNSt3__110error_codeC2B8nn200100IN9statusbar11BufferErrorETnNS_9enable_ifIXsr18is_error_code_enumIT_EE5valueEiE4typeELi0EEES5_.nstackwords
	.weak	_ZNSt3__110error_codeC2B8nn200100IN9statusbar11BufferErrorETnNS_9enable_ifIXsr18is_error_code_enumIT_EE5valueEiE4typeELi0EEES5_.nstackwords
	.set	_ZNSt3__110error_codeC2B8nn200100IN9statusbar11BufferErrorETnNS_9enable_ifIXsr18is_error_code_enumIT_EE5valueEiE4typeELi0EEES5_.nstackwords,((_ZN9statusbar15make_error_codeENS_11BufferErrorE.nstackwords) + 4)
	.globl	_ZNSt3__110error_codeC2B8nn200100IN9statusbar11BufferErrorETnNS_9enable_ifIXsr18is_error_code_enumIT_EE5valueEiE4typeELi0EEES5_.maxcores
	.weak	_ZNSt3__110error_codeC2B8nn200100IN9statusbar11BufferErrorETnNS_9enable_ifIXsr18is_error_code_enumIT_EE5valueEiE4typeELi0EEES5_.maxcores
	.set	_ZNSt3__110error_codeC2B8nn200100IN9statusbar11BufferErrorETnNS_9enable_ifIXsr18is_error_code_enumIT_EE5valueEiE4typeELi0EEES5_.maxcores,_ZN9statusbar15make_error_codeENS_11BufferErrorE.maxcores $M 1
	.globl	_ZNSt3__110error_codeC2B8nn200100IN9statusbar11BufferErrorETnNS_9enable_ifIXsr18is_error_code_enumIT_EE5valueEiE4typeELi0EEES5_.maxtimers
	.weak	_ZNSt3__110error_codeC2B8nn200100IN9statusbar11BufferErrorETnNS_9enable_ifIXsr18is_error_code_enumIT_EE5valueEiE4typeELi0EEES5_.maxtimers
	.set	_ZNSt3__110error_codeC2B8nn200100IN9statusbar11BufferErrorETnNS_9enable_ifIXsr18is_error_code_enumIT_EE5valueEiE4typeELi0EEES5_.maxtimers,_ZN9statusbar15make_error_codeENS_11BufferErrorE.maxtimers $M 0
	.globl	_ZNSt3__110error_codeC2B8nn200100IN9statusbar11BufferErrorETnNS_9enable_ifIXsr18is_error_code_enumIT_EE5valueEiE4typeELi0EEES5_.maxchanends
	.weak	_ZNSt3__110error_codeC2B8nn200100IN9statusbar11BufferErrorETnNS_9enable_ifIXsr18is_error_code_enumIT_EE5valueEiE4typeELi0EEES5_.maxchanends
	.set	_ZNSt3__110error_codeC2B8nn200100IN9statusbar11BufferErrorETnNS_9enable_ifIXsr18is_error_code_enumIT_EE5valueEiE4typeELi0EEES5_.maxchanends,_ZN9statusbar15make_error_codeENS_11BufferErrorE.maxchanends $M 0
	.globl	_ZN9statusbar25BufferDeserializerBuilder5parseIN4padl3ptp16TimestampMessageEQaaaasr3stdE23is_trivially_copyable_vIT_Entsr6traitsE18SerializableStructIS5_Entsr6traitsE7StdSpanIS5_EEERS0_PS5_.nstackwords
	.weak	_ZN9statusbar25BufferDeserializerBuilder5parseIN4padl3ptp16TimestampMessageEQaaaasr3stdE23is_trivially_copyable_vIT_Entsr6traitsE18SerializableStructIS5_Entsr6traitsE7StdSpanIS5_EEERS0_PS5_.nstackwords
	.set	_ZN9statusbar25BufferDeserializerBuilder5parseIN4padl3ptp16TimestampMessageEQaaaasr3stdE23is_trivially_copyable_vIT_Entsr6traitsE18SerializableStructIS5_Entsr6traitsE7StdSpanIS5_EEERS0_PS5_.nstackwords,((_ZN9statusbar18BufferDeserializer5parseIN4padl3ptp16TimestampMessageEQaaaasr3stdE23is_trivially_copyable_vIT_Entsr6traitsE18SerializableStructIS5_Entsr6traitsE7StdSpanIS5_EEENSt3__18expectedIvNS6_10error_codeEEEPS5_.nstackwords) + 6)
	.globl	_ZN9statusbar25BufferDeserializerBuilder5parseIN4padl3ptp16TimestampMessageEQaaaasr3stdE23is_trivially_copyable_vIT_Entsr6traitsE18SerializableStructIS5_Entsr6traitsE7StdSpanIS5_EEERS0_PS5_.maxcores
	.weak	_ZN9statusbar25BufferDeserializerBuilder5parseIN4padl3ptp16TimestampMessageEQaaaasr3stdE23is_trivially_copyable_vIT_Entsr6traitsE18SerializableStructIS5_Entsr6traitsE7StdSpanIS5_EEERS0_PS5_.maxcores
	.set	_ZN9statusbar25BufferDeserializerBuilder5parseIN4padl3ptp16TimestampMessageEQaaaasr3stdE23is_trivially_copyable_vIT_Entsr6traitsE18SerializableStructIS5_Entsr6traitsE7StdSpanIS5_EEERS0_PS5_.maxcores,_ZN9statusbar18BufferDeserializer5parseIN4padl3ptp16TimestampMessageEQaaaasr3stdE23is_trivially_copyable_vIT_Entsr6traitsE18SerializableStructIS5_Entsr6traitsE7StdSpanIS5_EEENSt3__18expectedIvNS6_10error_codeEEEPS5_.maxcores $M 1
	.globl	_ZN9statusbar25BufferDeserializerBuilder5parseIN4padl3ptp16TimestampMessageEQaaaasr3stdE23is_trivially_copyable_vIT_Entsr6traitsE18SerializableStructIS5_Entsr6traitsE7StdSpanIS5_EEERS0_PS5_.maxtimers
	.weak	_ZN9statusbar25BufferDeserializerBuilder5parseIN4padl3ptp16TimestampMessageEQaaaasr3stdE23is_trivially_copyable_vIT_Entsr6traitsE18SerializableStructIS5_Entsr6traitsE7StdSpanIS5_EEERS0_PS5_.maxtimers
	.set	_ZN9statusbar25BufferDeserializerBuilder5parseIN4padl3ptp16TimestampMessageEQaaaasr3stdE23is_trivially_copyable_vIT_Entsr6traitsE18SerializableStructIS5_Entsr6traitsE7StdSpanIS5_EEERS0_PS5_.maxtimers,_ZN9statusbar18BufferDeserializer5parseIN4padl3ptp16TimestampMessageEQaaaasr3stdE23is_trivially_copyable_vIT_Entsr6traitsE18SerializableStructIS5_Entsr6traitsE7StdSpanIS5_EEENSt3__18expectedIvNS6_10error_codeEEEPS5_.maxtimers $M 0
	.globl	_ZN9statusbar25BufferDeserializerBuilder5parseIN4padl3ptp16TimestampMessageEQaaaasr3stdE23is_trivially_copyable_vIT_Entsr6traitsE18SerializableStructIS5_Entsr6traitsE7StdSpanIS5_EEERS0_PS5_.maxchanends
	.weak	_ZN9statusbar25BufferDeserializerBuilder5parseIN4padl3ptp16TimestampMessageEQaaaasr3stdE23is_trivially_copyable_vIT_Entsr6traitsE18SerializableStructIS5_Entsr6traitsE7StdSpanIS5_EEERS0_PS5_.maxchanends
	.set	_ZN9statusbar25BufferDeserializerBuilder5parseIN4padl3ptp16TimestampMessageEQaaaasr3stdE23is_trivially_copyable_vIT_Entsr6traitsE18SerializableStructIS5_Entsr6traitsE7StdSpanIS5_EEERS0_PS5_.maxchanends,_ZN9statusbar18BufferDeserializer5parseIN4padl3ptp16TimestampMessageEQaaaasr3stdE23is_trivially_copyable_vIT_Entsr6traitsE18SerializableStructIS5_Entsr6traitsE7StdSpanIS5_EEENSt3__18expectedIvNS6_10error_codeEEEPS5_.maxchanends $M 0
	.globl	_ZN9statusbar18BufferDeserializer5parseIN4padl3ptp16TimestampMessageEQaaaasr3stdE23is_trivially_copyable_vIT_Entsr6traitsE18SerializableStructIS5_Entsr6traitsE7StdSpanIS5_EEENSt3__18expectedIvNS6_10error_codeEEEPS5_.nstackwords
	.weak	_ZN9statusbar18BufferDeserializer5parseIN4padl3ptp16TimestampMessageEQaaaasr3stdE23is_trivially_copyable_vIT_Entsr6traitsE18SerializableStructIS5_Entsr6traitsE7StdSpanIS5_EEENSt3__18expectedIvNS6_10error_codeEEEPS5_.nstackwords
	.set	_ZN9statusbar18BufferDeserializer5parseIN4padl3ptp16TimestampMessageEQaaaasr3stdE23is_trivially_copyable_vIT_Entsr6traitsE18SerializableStructIS5_Entsr6traitsE7StdSpanIS5_EEENSt3__18expectedIvNS6_10error_codeEEEPS5_.nstackwords,((_ZNSt3__110error_codeC2B8nn200100IN9statusbar11BufferErrorETnNS_9enable_ifIXsr18is_error_code_enumIT_EE5valueEiE4typeELi0EEES5_.nstackwords $M memcpy.nstackwords) + 4)
	.globl	_ZN9statusbar18BufferDeserializer5parseIN4padl3ptp16TimestampMessageEQaaaasr3stdE23is_trivially_copyable_vIT_Entsr6traitsE18SerializableStructIS5_Entsr6traitsE7StdSpanIS5_EEENSt3__18expectedIvNS6_10error_codeEEEPS5_.maxcores
	.weak	_ZN9statusbar18BufferDeserializer5parseIN4padl3ptp16TimestampMessageEQaaaasr3stdE23is_trivially_copyable_vIT_Entsr6traitsE18SerializableStructIS5_Entsr6traitsE7StdSpanIS5_EEENSt3__18expectedIvNS6_10error_codeEEEPS5_.maxcores
	.set	_ZN9statusbar18BufferDeserializer5parseIN4padl3ptp16TimestampMessageEQaaaasr3stdE23is_trivially_copyable_vIT_Entsr6traitsE18SerializableStructIS5_Entsr6traitsE7StdSpanIS5_EEENSt3__18expectedIvNS6_10error_codeEEEPS5_.maxcores,_ZNSt3__110error_codeC2B8nn200100IN9statusbar11BufferErrorETnNS_9enable_ifIXsr18is_error_code_enumIT_EE5valueEiE4typeELi0EEES5_.maxcores $M memcpy.maxcores $M 1
	.globl	_ZN9statusbar18BufferDeserializer5parseIN4padl3ptp16TimestampMessageEQaaaasr3stdE23is_trivially_copyable_vIT_Entsr6traitsE18SerializableStructIS5_Entsr6traitsE7StdSpanIS5_EEENSt3__18expectedIvNS6_10error_codeEEEPS5_.maxtimers
	.weak	_ZN9statusbar18BufferDeserializer5parseIN4padl3ptp16TimestampMessageEQaaaasr3stdE23is_trivially_copyable_vIT_Entsr6traitsE18SerializableStructIS5_Entsr6traitsE7StdSpanIS5_EEENSt3__18expectedIvNS6_10error_codeEEEPS5_.maxtimers
	.set	_ZN9statusbar18BufferDeserializer5parseIN4padl3ptp16TimestampMessageEQaaaasr3stdE23is_trivially_copyable_vIT_Entsr6traitsE18SerializableStructIS5_Entsr6traitsE7StdSpanIS5_EEENSt3__18expectedIvNS6_10error_codeEEEPS5_.maxtimers,_ZNSt3__110error_codeC2B8nn200100IN9statusbar11BufferErrorETnNS_9enable_ifIXsr18is_error_code_enumIT_EE5valueEiE4typeELi0EEES5_.maxtimers $M memcpy.maxtimers $M 0
	.globl	_ZN9statusbar18BufferDeserializer5parseIN4padl3ptp16TimestampMessageEQaaaasr3stdE23is_trivially_copyable_vIT_Entsr6traitsE18SerializableStructIS5_Entsr6traitsE7StdSpanIS5_EEENSt3__18expectedIvNS6_10error_codeEEEPS5_.maxchanends
	.weak	_ZN9statusbar18BufferDeserializer5parseIN4padl3ptp16TimestampMessageEQaaaasr3stdE23is_trivially_copyable_vIT_Entsr6traitsE18SerializableStructIS5_Entsr6traitsE7StdSpanIS5_EEENSt3__18expectedIvNS6_10error_codeEEEPS5_.maxchanends
	.set	_ZN9statusbar18BufferDeserializer5parseIN4padl3ptp16TimestampMessageEQaaaasr3stdE23is_trivially_copyable_vIT_Entsr6traitsE18SerializableStructIS5_Entsr6traitsE7StdSpanIS5_EEENSt3__18expectedIvNS6_10error_codeEEEPS5_.maxchanends,_ZNSt3__110error_codeC2B8nn200100IN9statusbar11BufferErrorETnNS_9enable_ifIXsr18is_error_code_enumIT_EE5valueEiE4typeELi0EEES5_.maxchanends $M memcpy.maxchanends $M 0
	.globl	_ZN9statusbar25BufferDeserializerBuilder5parseIN4padl3ptp16DelayRespMessageEQaaaasr3stdE23is_trivially_copyable_vIT_Entsr6traitsE18SerializableStructIS5_Entsr6traitsE7StdSpanIS5_EEERS0_PS5_.nstackwords
	.weak	_ZN9statusbar25BufferDeserializerBuilder5parseIN4padl3ptp16DelayRespMessageEQaaaasr3stdE23is_trivially_copyable_vIT_Entsr6traitsE18SerializableStructIS5_Entsr6traitsE7StdSpanIS5_EEERS0_PS5_.nstackwords
	.set	_ZN9statusbar25BufferDeserializerBuilder5parseIN4padl3ptp16DelayRespMessageEQaaaasr3stdE23is_trivially_copyable_vIT_Entsr6traitsE18SerializableStructIS5_Entsr6traitsE7StdSpanIS5_EEERS0_PS5_.nstackwords,((_ZN9statusbar18BufferDeserializer5parseIN4padl3ptp16DelayRespMessageEQaaaasr3stdE23is_trivially_copyable_vIT_Entsr6traitsE18SerializableStructIS5_Entsr6traitsE7StdSpanIS5_EEENSt3__18expectedIvNS6_10error_codeEEEPS5_.nstackwords) + 6)
	.globl	_ZN9statusbar25BufferDeserializerBuilder5parseIN4padl3ptp16DelayRespMessageEQaaaasr3stdE23is_trivially_copyable_vIT_Entsr6traitsE18SerializableStructIS5_Entsr6traitsE7StdSpanIS5_EEERS0_PS5_.maxcores
	.weak	_ZN9statusbar25BufferDeserializerBuilder5parseIN4padl3ptp16DelayRespMessageEQaaaasr3stdE23is_trivially_copyable_vIT_Entsr6traitsE18SerializableStructIS5_Entsr6traitsE7StdSpanIS5_EEERS0_PS5_.maxcores
	.set	_ZN9statusbar25BufferDeserializerBuilder5parseIN4padl3ptp16DelayRespMessageEQaaaasr3stdE23is_trivially_copyable_vIT_Entsr6traitsE18SerializableStructIS5_Entsr6traitsE7StdSpanIS5_EEERS0_PS5_.maxcores,_ZN9statusbar18BufferDeserializer5parseIN4padl3ptp16DelayRespMessageEQaaaasr3stdE23is_trivially_copyable_vIT_Entsr6traitsE18SerializableStructIS5_Entsr6traitsE7StdSpanIS5_EEENSt3__18expectedIvNS6_10error_codeEEEPS5_.maxcores $M 1
	.globl	_ZN9statusbar25BufferDeserializerBuilder5parseIN4padl3ptp16DelayRespMessageEQaaaasr3stdE23is_trivially_copyable_vIT_Entsr6traitsE18SerializableStructIS5_Entsr6traitsE7StdSpanIS5_EEERS0_PS5_.maxtimers
	.weak	_ZN9statusbar25BufferDeserializerBuilder5parseIN4padl3ptp16DelayRespMessageEQaaaasr3stdE23is_trivially_copyable_vIT_Entsr6traitsE18SerializableStructIS5_Entsr6traitsE7StdSpanIS5_EEERS0_PS5_.maxtimers
	.set	_ZN9statusbar25BufferDeserializerBuilder5parseIN4padl3ptp16DelayRespMessageEQaaaasr3stdE23is_trivially_copyable_vIT_Entsr6traitsE18SerializableStructIS5_Entsr6traitsE7StdSpanIS5_EEERS0_PS5_.maxtimers,_ZN9statusbar18BufferDeserializer5parseIN4padl3ptp16DelayRespMessageEQaaaasr3stdE23is_trivially_copyable_vIT_Entsr6traitsE18SerializableStructIS5_Entsr6traitsE7StdSpanIS5_EEENSt3__18expectedIvNS6_10error_codeEEEPS5_.maxtimers $M 0
	.globl	_ZN9statusbar25BufferDeserializerBuilder5parseIN4padl3ptp16DelayRespMessageEQaaaasr3stdE23is_trivially_copyable_vIT_Entsr6traitsE18SerializableStructIS5_Entsr6traitsE7StdSpanIS5_EEERS0_PS5_.maxchanends
	.weak	_ZN9statusbar25BufferDeserializerBuilder5parseIN4padl3ptp16DelayRespMessageEQaaaasr3stdE23is_trivially_copyable_vIT_Entsr6traitsE18SerializableStructIS5_Entsr6traitsE7StdSpanIS5_EEERS0_PS5_.maxchanends
	.set	_ZN9statusbar25BufferDeserializerBuilder5parseIN4padl3ptp16DelayRespMessageEQaaaasr3stdE23is_trivially_copyable_vIT_Entsr6traitsE18SerializableStructIS5_Entsr6traitsE7StdSpanIS5_EEERS0_PS5_.maxchanends,_ZN9statusbar18BufferDeserializer5parseIN4padl3ptp16DelayRespMessageEQaaaasr3stdE23is_trivially_copyable_vIT_Entsr6traitsE18SerializableStructIS5_Entsr6traitsE7StdSpanIS5_EEENSt3__18expectedIvNS6_10error_codeEEEPS5_.maxchanends $M 0
	.globl	_ZN9statusbar18BufferDeserializer5parseIN4padl3ptp16DelayRespMessageEQaaaasr3stdE23is_trivially_copyable_vIT_Entsr6traitsE18SerializableStructIS5_Entsr6traitsE7StdSpanIS5_EEENSt3__18expectedIvNS6_10error_codeEEEPS5_.nstackwords
	.weak	_ZN9statusbar18BufferDeserializer5parseIN4padl3ptp16DelayRespMessageEQaaaasr3stdE23is_trivially_copyable_vIT_Entsr6traitsE18SerializableStructIS5_Entsr6traitsE7StdSpanIS5_EEENSt3__18expectedIvNS6_10error_codeEEEPS5_.nstackwords
	.set	_ZN9statusbar18BufferDeserializer5parseIN4padl3ptp16DelayRespMessageEQaaaasr3stdE23is_trivially_copyable_vIT_Entsr6traitsE18SerializableStructIS5_Entsr6traitsE7StdSpanIS5_EEENSt3__18expectedIvNS6_10error_codeEEEPS5_.nstackwords,((_ZNSt3__110error_codeC2B8nn200100IN9statusbar11BufferErrorETnNS_9enable_ifIXsr18is_error_code_enumIT_EE5valueEiE4typeELi0EEES5_.nstackwords $M memcpy.nstackwords) + 4)
	.globl	_ZN9statusbar18BufferDeserializer5parseIN4padl3ptp16DelayRespMessageEQaaaasr3stdE23is_trivially_copyable_vIT_Entsr6traitsE18SerializableStructIS5_Entsr6traitsE7StdSpanIS5_EEENSt3__18expectedIvNS6_10error_codeEEEPS5_.maxcores
	.weak	_ZN9statusbar18BufferDeserializer5parseIN4padl3ptp16DelayRespMessageEQaaaasr3stdE23is_trivially_copyable_vIT_Entsr6traitsE18SerializableStructIS5_Entsr6traitsE7StdSpanIS5_EEENSt3__18expectedIvNS6_10error_codeEEEPS5_.maxcores
	.set	_ZN9statusbar18BufferDeserializer5parseIN4padl3ptp16DelayRespMessageEQaaaasr3stdE23is_trivially_copyable_vIT_Entsr6traitsE18SerializableStructIS5_Entsr6traitsE7StdSpanIS5_EEENSt3__18expectedIvNS6_10error_codeEEEPS5_.maxcores,_ZNSt3__110error_codeC2B8nn200100IN9statusbar11BufferErrorETnNS_9enable_ifIXsr18is_error_code_enumIT_EE5valueEiE4typeELi0EEES5_.maxcores $M memcpy.maxcores $M 1
	.globl	_ZN9statusbar18BufferDeserializer5parseIN4padl3ptp16DelayRespMessageEQaaaasr3stdE23is_trivially_copyable_vIT_Entsr6traitsE18SerializableStructIS5_Entsr6traitsE7StdSpanIS5_EEENSt3__18expectedIvNS6_10error_codeEEEPS5_.maxtimers
	.weak	_ZN9statusbar18BufferDeserializer5parseIN4padl3ptp16DelayRespMessageEQaaaasr3stdE23is_trivially_copyable_vIT_Entsr6traitsE18SerializableStructIS5_Entsr6traitsE7StdSpanIS5_EEENSt3__18expectedIvNS6_10error_codeEEEPS5_.maxtimers
	.set	_ZN9statusbar18BufferDeserializer5parseIN4padl3ptp16DelayRespMessageEQaaaasr3stdE23is_trivially_copyable_vIT_Entsr6traitsE18SerializableStructIS5_Entsr6traitsE7StdSpanIS5_EEENSt3__18expectedIvNS6_10error_codeEEEPS5_.maxtimers,_ZNSt3__110error_codeC2B8nn200100IN9statusbar11BufferErrorETnNS_9enable_ifIXsr18is_error_code_enumIT_EE5valueEiE4typeELi0EEES5_.maxtimers $M memcpy.maxtimers $M 0
	.globl	_ZN9statusbar18BufferDeserializer5parseIN4padl3ptp16DelayRespMessageEQaaaasr3stdE23is_trivially_copyable_vIT_Entsr6traitsE18SerializableStructIS5_Entsr6traitsE7StdSpanIS5_EEENSt3__18expectedIvNS6_10error_codeEEEPS5_.maxchanends
	.weak	_ZN9statusbar18BufferDeserializer5parseIN4padl3ptp16DelayRespMessageEQaaaasr3stdE23is_trivially_copyable_vIT_Entsr6traitsE18SerializableStructIS5_Entsr6traitsE7StdSpanIS5_EEENSt3__18expectedIvNS6_10error_codeEEEPS5_.maxchanends
	.set	_ZN9statusbar18BufferDeserializer5parseIN4padl3ptp16DelayRespMessageEQaaaasr3stdE23is_trivially_copyable_vIT_Entsr6traitsE18SerializableStructIS5_Entsr6traitsE7StdSpanIS5_EEENSt3__18expectedIvNS6_10error_codeEEEPS5_.maxchanends,_ZNSt3__110error_codeC2B8nn200100IN9statusbar11BufferErrorETnNS_9enable_ifIXsr18is_error_code_enumIT_EE5valueEiE4typeELi0EEES5_.maxchanends $M memcpy.maxchanends $M 0
	.globl	_ZN9statusbar25BufferDeserializerBuilder5parseIN4padl3ptp15AnnounceMessageEQaaaasr3stdE23is_trivially_copyable_vIT_Entsr6traitsE18SerializableStructIS5_Entsr6traitsE7StdSpanIS5_EEERS0_PS5_.nstackwords
	.weak	_ZN9statusbar25BufferDeserializerBuilder5parseIN4padl3ptp15AnnounceMessageEQaaaasr3stdE23is_trivially_copyable_vIT_Entsr6traitsE18SerializableStructIS5_Entsr6traitsE7StdSpanIS5_EEERS0_PS5_.nstackwords
	.set	_ZN9statusbar25BufferDeserializerBuilder5parseIN4padl3ptp15AnnounceMessageEQaaaasr3stdE23is_trivially_copyable_vIT_Entsr6traitsE18SerializableStructIS5_Entsr6traitsE7StdSpanIS5_EEERS0_PS5_.nstackwords,((_ZN9statusbar18BufferDeserializer5parseIN4padl3ptp15AnnounceMessageEQaaaasr3stdE23is_trivially_copyable_vIT_Entsr6traitsE18SerializableStructIS5_Entsr6traitsE7StdSpanIS5_EEENSt3__18expectedIvNS6_10error_codeEEEPS5_.nstackwords) + 6)
	.globl	_ZN9statusbar25BufferDeserializerBuilder5parseIN4padl3ptp15AnnounceMessageEQaaaasr3stdE23is_trivially_copyable_vIT_Entsr6traitsE18SerializableStructIS5_Entsr6traitsE7StdSpanIS5_EEERS0_PS5_.maxcores
	.weak	_ZN9statusbar25BufferDeserializerBuilder5parseIN4padl3ptp15AnnounceMessageEQaaaasr3stdE23is_trivially_copyable_vIT_Entsr6traitsE18SerializableStructIS5_Entsr6traitsE7StdSpanIS5_EEERS0_PS5_.maxcores
	.set	_ZN9statusbar25BufferDeserializerBuilder5parseIN4padl3ptp15AnnounceMessageEQaaaasr3stdE23is_trivially_copyable_vIT_Entsr6traitsE18SerializableStructIS5_Entsr6traitsE7StdSpanIS5_EEERS0_PS5_.maxcores,_ZN9statusbar18BufferDeserializer5parseIN4padl3ptp15AnnounceMessageEQaaaasr3stdE23is_trivially_copyable_vIT_Entsr6traitsE18SerializableStructIS5_Entsr6traitsE7StdSpanIS5_EEENSt3__18expectedIvNS6_10error_codeEEEPS5_.maxcores $M 1
	.globl	_ZN9statusbar25BufferDeserializerBuilder5parseIN4padl3ptp15AnnounceMessageEQaaaasr3stdE23is_trivially_copyable_vIT_Entsr6traitsE18SerializableStructIS5_Entsr6traitsE7StdSpanIS5_EEERS0_PS5_.maxtimers
	.weak	_ZN9statusbar25BufferDeserializerBuilder5parseIN4padl3ptp15AnnounceMessageEQaaaasr3stdE23is_trivially_copyable_vIT_Entsr6traitsE18SerializableStructIS5_Entsr6traitsE7StdSpanIS5_EEERS0_PS5_.maxtimers
	.set	_ZN9statusbar25BufferDeserializerBuilder5parseIN4padl3ptp15AnnounceMessageEQaaaasr3stdE23is_trivially_copyable_vIT_Entsr6traitsE18SerializableStructIS5_Entsr6traitsE7StdSpanIS5_EEERS0_PS5_.maxtimers,_ZN9statusbar18BufferDeserializer5parseIN4padl3ptp15AnnounceMessageEQaaaasr3stdE23is_trivially_copyable_vIT_Entsr6traitsE18SerializableStructIS5_Entsr6traitsE7StdSpanIS5_EEENSt3__18expectedIvNS6_10error_codeEEEPS5_.maxtimers $M 0
	.globl	_ZN9statusbar25BufferDeserializerBuilder5parseIN4padl3ptp15AnnounceMessageEQaaaasr3stdE23is_trivially_copyable_vIT_Entsr6traitsE18SerializableStructIS5_Entsr6traitsE7StdSpanIS5_EEERS0_PS5_.maxchanends
	.weak	_ZN9statusbar25BufferDeserializerBuilder5parseIN4padl3ptp15AnnounceMessageEQaaaasr3stdE23is_trivially_copyable_vIT_Entsr6traitsE18SerializableStructIS5_Entsr6traitsE7StdSpanIS5_EEERS0_PS5_.maxchanends
	.set	_ZN9statusbar25BufferDeserializerBuilder5parseIN4padl3ptp15AnnounceMessageEQaaaasr3stdE23is_trivially_copyable_vIT_Entsr6traitsE18SerializableStructIS5_Entsr6traitsE7StdSpanIS5_EEERS0_PS5_.maxchanends,_ZN9statusbar18BufferDeserializer5parseIN4padl3ptp15AnnounceMessageEQaaaasr3stdE23is_trivially_copyable_vIT_Entsr6traitsE18SerializableStructIS5_Entsr6traitsE7StdSpanIS5_EEENSt3__18expectedIvNS6_10error_codeEEEPS5_.maxchanends $M 0
	.globl	_ZN9statusbar18BufferDeserializer5parseIN4padl3ptp15AnnounceMessageEQaaaasr3stdE23is_trivially_copyable_vIT_Entsr6traitsE18SerializableStructIS5_Entsr6traitsE7StdSpanIS5_EEENSt3__18expectedIvNS6_10error_codeEEEPS5_.nstackwords
	.weak	_ZN9statusbar18BufferDeserializer5parseIN4padl3ptp15AnnounceMessageEQaaaasr3stdE23is_trivially_copyable_vIT_Entsr6traitsE18SerializableStructIS5_Entsr6traitsE7StdSpanIS5_EEENSt3__18expectedIvNS6_10error_codeEEEPS5_.nstackwords
	.set	_ZN9statusbar18BufferDeserializer5parseIN4padl3ptp15AnnounceMessageEQaaaasr3stdE23is_trivially_copyable_vIT_Entsr6traitsE18SerializableStructIS5_Entsr6traitsE7StdSpanIS5_EEENSt3__18expectedIvNS6_10error_codeEEEPS5_.nstackwords,((_ZNSt3__110error_codeC2B8nn200100IN9statusbar11BufferErrorETnNS_9enable_ifIXsr18is_error_code_enumIT_EE5valueEiE4typeELi0EEES5_.nstackwords $M memcpy.nstackwords) + 4)
	.globl	_ZN9statusbar18BufferDeserializer5parseIN4padl3ptp15AnnounceMessageEQaaaasr3stdE23is_trivially_copyable_vIT_Entsr6traitsE18SerializableStructIS5_Entsr6traitsE7StdSpanIS5_EEENSt3__18expectedIvNS6_10error_codeEEEPS5_.maxcores
	.weak	_ZN9statusbar18BufferDeserializer5parseIN4padl3ptp15AnnounceMessageEQaaaasr3stdE23is_trivially_copyable_vIT_Entsr6traitsE18SerializableStructIS5_Entsr6traitsE7StdSpanIS5_EEENSt3__18expectedIvNS6_10error_codeEEEPS5_.maxcores
	.set	_ZN9statusbar18BufferDeserializer5parseIN4padl3ptp15AnnounceMessageEQaaaasr3stdE23is_trivially_copyable_vIT_Entsr6traitsE18SerializableStructIS5_Entsr6traitsE7StdSpanIS5_EEENSt3__18expectedIvNS6_10error_codeEEEPS5_.maxcores,_ZNSt3__110error_codeC2B8nn200100IN9statusbar11BufferErrorETnNS_9enable_ifIXsr18is_error_code_enumIT_EE5valueEiE4typeELi0EEES5_.maxcores $M memcpy.maxcores $M 1
	.globl	_ZN9statusbar18BufferDeserializer5parseIN4padl3ptp15AnnounceMessageEQaaaasr3stdE23is_trivially_copyable_vIT_Entsr6traitsE18SerializableStructIS5_Entsr6traitsE7StdSpanIS5_EEENSt3__18expectedIvNS6_10error_codeEEEPS5_.maxtimers
	.weak	_ZN9statusbar18BufferDeserializer5parseIN4padl3ptp15AnnounceMessageEQaaaasr3stdE23is_trivially_copyable_vIT_Entsr6traitsE18SerializableStructIS5_Entsr6traitsE7StdSpanIS5_EEENSt3__18expectedIvNS6_10error_codeEEEPS5_.maxtimers
	.set	_ZN9statusbar18BufferDeserializer5parseIN4padl3ptp15AnnounceMessageEQaaaasr3stdE23is_trivially_copyable_vIT_Entsr6traitsE18SerializableStructIS5_Entsr6traitsE7StdSpanIS5_EEENSt3__18expectedIvNS6_10error_codeEEEPS5_.maxtimers,_ZNSt3__110error_codeC2B8nn200100IN9statusbar11BufferErrorETnNS_9enable_ifIXsr18is_error_code_enumIT_EE5valueEiE4typeELi0EEES5_.maxtimers $M memcpy.maxtimers $M 0
	.globl	_ZN9statusbar18BufferDeserializer5parseIN4padl3ptp15AnnounceMessageEQaaaasr3stdE23is_trivially_copyable_vIT_Entsr6traitsE18SerializableStructIS5_Entsr6traitsE7StdSpanIS5_EEENSt3__18expectedIvNS6_10error_codeEEEPS5_.maxchanends
	.weak	_ZN9statusbar18BufferDeserializer5parseIN4padl3ptp15AnnounceMessageEQaaaasr3stdE23is_trivially_copyable_vIT_Entsr6traitsE18SerializableStructIS5_Entsr6traitsE7StdSpanIS5_EEENSt3__18expectedIvNS6_10error_codeEEEPS5_.maxchanends
	.set	_ZN9statusbar18BufferDeserializer5parseIN4padl3ptp15AnnounceMessageEQaaaasr3stdE23is_trivially_copyable_vIT_Entsr6traitsE18SerializableStructIS5_Entsr6traitsE7StdSpanIS5_EEENSt3__18expectedIvNS6_10error_codeEEEPS5_.maxchanends,_ZNSt3__110error_codeC2B8nn200100IN9statusbar11BufferErrorETnNS_9enable_ifIXsr18is_error_code_enumIT_EE5valueEiE4typeELi0EEES5_.maxchanends $M memcpy.maxchanends $M 0
