	.issue_mode single
	.file	"rtp_frame.cpp"
	.section	.cp.rodata.cst4,"aMc",@progbits,4
	.p2align	2
.LCPI0_0:
	.long	65536
	.text
	.globl	_ZN4padl3rtp15parse_udp_frameENSt3__14spanIKhLj4294967295EEE
	.p2align	2
	.type	_ZN4padl3rtp15parse_udp_frameENSt3__14spanIKhLj4294967295EEE,@function
	.cc_top _ZN4padl3rtp15parse_udp_frameENSt3__14spanIKhLj4294967295EEE.function,_ZN4padl3rtp15parse_udp_frameENSt3__14spanIKhLj4294967295EEE
	.p2align 2
_ZN4padl3rtp15parse_udp_frameENSt3__14spanIKhLj4294967295EEE:
	ENTSP_lu6 32
	stw r4, sp[30]
	stw r5, sp[29]
	stw r6, sp[28]
	stw r7, sp[27]
	stw r8, sp[26]
	stw r9, sp[25]
	stw r10, sp[24]
	mov r5, r0
	ldw r0, r1[0]
	stw r0, sp[10]
	ldw r0, r1[1]
	stw r0, sp[11]
	ldaw r6, sp[12]
	ldc r1, 0
	ldc r2, 18
	mov r0, r6
	bl memset
	ldw r10, sp[10]
	ldw r8, sp[11]
	stw r8, sp[20]
	stw r10, sp[19]
	ldaw r4, sp[21]
	ldaw r1, sp[19]
	mov r0, r4
	mov r2, r6
	bl _ZN9statusbar4ieee8can_loadENSt3__14spanIKhLj4294967295EEEPKNS0_13EthernetFrameE
	ldc r0, 8
	stw r4, sp[9]
	ld8u r0, r4[r0]
	eq r0, r0, 1
	bf r0, .LBB0_2
	stw r10, sp[17]
	stw r8, sp[18]
	ldaw r0, sp[17]
	ldaw r1, sp[12]
	bl _ZN9statusbar4ieee14load_uncheckedENSt3__14spanIKhLj4294967295EEEPNS0_13EthernetFrameE
	sub r7, r8, r0
	add r9, r0, r10
	bu .LBB0_3
.LBB0_2:
	ldw r0, sp[21]
	mov r7, r8
	mov r9, r10
	bt r0, .LBB0_4
.LBB0_3:
	ldaw r0, sp[16]
	ldc r1, 16
	ld8u r1, r6[r1]
	mkmsk r4, 1
	ld8u r0, r0[r4]
	shl r0, r0, 8
	or r0, r0, r1
	zext r0, 16
	eq r0, r0, 8
	bf r0, .LBB0_4
	stw r5, sp[8]
	ldc r0, 20
	lsu r0, r7, r0
	bf r0, .LBB0_6
	ldaw r0, sp[21]
	mkmsk r1, 2
	bl _ZN9statusbar15make_error_codeENS_11BufferErrorE
	ldw r0, sp[21]
	bt r0, .LBB0_21
	mkmsk r1, 1
	ldc r0, 0
	stw r7, sp[3]
	stw r0, sp[1]
	mov r5, r0
	stw r0, sp[6]
	stw r0, sp[7]
	mov r2, r0
	stw r0, sp[2]
	bu .LBB0_9
.LBB0_4:
	ldc r0, 0
	mov r1, r0
	st8 r1, r5[r1]
	ldc r0, 40
	st8 r1, r5[r0]
	bu .LBB0_36
.LBB0_6:
	ldc r0, 0
	ld8u r0, r9[r0]
	stw r0, sp[5]
	ld8u r0, r9[r4]
	stw r0, sp[6]
	ldc r0, 2
	ld8u r0, r9[r0]
	mkmsk r1, 2
	ld8u r1, r9[r1]
	shl r1, r1, 8
	or r0, r1, r0
	stw r0, sp[7]
	ldc r0, 6
	ld8u r0, r9[r0]
	mkmsk r1, 3
	ld8u r1, r9[r1]
	shl r1, r1, 8
	or r0, r1, r0
	stw r0, sp[4]
	ldc r0, 8
	ld8u r0, r9[r0]
	stw r0, sp[2]
	ldc r0, 9
	ld8u r5, r9[r0]
	ldaw r0, r9[3]
	bl __misaligned_load
	stw r0, sp[1]
	ldaw r0, r9[4]
	bl __misaligned_load
	ldaw r1, r7[-5]
	stw r1, sp[3]
	ldaw r9, r9[5]
	ldc r1, 17
	eq r2, r5, r1
	ldw r5, sp[5]
	ldc r1, 65343
	ldw r3, sp[4]
	and r1, r3, r1
	eq r1, r1, 0
	ldw r3, sp[6]
	shr r3, r3, 2
	stw r3, sp[6]
.LBB0_9:
	ldc r3, 240
	and r3, r5, r3
	ldc r11, 64
	eq r3, r3, r11
	bf r3, .LBB0_21
	mov r3, r5
	zext r3, 4
	ldc r11, 5
	lsu r3, r3, r11
	bt r3, .LBB0_21
	bf r2, .LBB0_21
	bf r1, .LBB0_21
	ldw r1, sp[7]
	byterev r1, r1
	shr r3, r1, 16
	ldc r1, 8
	ldaw r1, r1[r5]
	ldc r2, 252
	and r1, r1, r2
	lsu r1, r3, r1
	bt r1, .LBB0_21
	lsu r1, r7, r3
	bt r1, .LBB0_21
	shl r5, r5, 2
	zext r5, 8
	bf r5, .LBB0_21
	stw r3, sp[7]
	add r1, r6, 6
	stw r1, sp[5]
	sub r1, r8, r7
	add r2, r10, r1
	mkmsk r3, 32
	ldc r1, 0
.LBB0_17:
	add r11, r2, r4
	ld8u r11, r11[r3]
	shl r11, r11, 8
	ld8u r7, r2[r4]
	or r11, r11, r7
	add r1, r11, r1
	add r4, r4, 2
	lsu r11, r4, r5
	bt r11, .LBB0_17
	ldw r2, cp[.LCPI0_0]
	lsu r3, r1, r2
	mkmsk r2, 16
	bt r3, .LBB0_20
.LBB0_19:
	shr r3, r1, 16
	zext r1, 16
	add r1, r1, r3
	lsu r3, r2, r1
	bt r3, .LBB0_19
.LBB0_20:
	eq r1, r1, r2
	bf r1, .LBB0_21
	ldaw r1, r5[-5]
	ldw r7, sp[3]
	lsu r2, r7, r1
	stw r0, sp[4]
	bf r2, .LBB0_23
	ldaw r0, sp[21]
	mkmsk r1, 2
	bl _ZN9statusbar15make_error_codeENS_11BufferErrorE
	ldw r7, sp[3]
	ldw r0, sp[21]
	bt r0, .LBB0_30
	bu .LBB0_25
.LBB0_21:
	ldw r1, sp[8]
	ldc r0, 0
	mov r2, r0
	st8 r2, r1[r2]
	ldc r0, 40
	st8 r2, r1[r0]
.LBB0_36:
	ldw r10, sp[24]
	ldw r9, sp[25]
	ldw r8, sp[26]
	ldw r7, sp[27]
	ldw r6, sp[28]
	ldw r5, sp[29]
	ldw r4, sp[30]
	retsp 32
.LBB0_23:
	sub r7, r7, r1
	add r9, r1, r9
.LBB0_25:
	ldc r0, 8
	lsu r0, r7, r0
	bf r0, .LBB0_26
	ldaw r0, sp[21]
	mkmsk r1, 2
	bl _ZN9statusbar15make_error_codeENS_11BufferErrorE
	ldw r0, sp[21]
	ldc r1, 5
	bt r0, .LBB0_30
	ldc r4, 0
	mov r2, r4
	mov r9, r4
	bu .LBB0_29
.LBB0_26:
	add r0, r9, 4
	bl __misaligned_load
	mov r4, r0
	mov r0, r9
	bl __misaligned_load
	mov r9, r0
	shr r0, r9, 16
	shl r1, r4, 16
	or r2, r0, r1
	sub r7, r7, 8
	ldc r1, 5
.LBB0_29:
	byterev r0, r4
	shr r4, r0, 16
	ldw r0, sp[7]
	sub r0, r0, r5
	eq r0, r0, r4
	bf r0, .LBB0_30
	ldc r0, 4
	ld8u r0, r6[r0]
	ld8u r1, r6[r1]
	shl r1, r1, 8
	or r0, r1, r0
	ldaw r1, sp[22]
	ldc r3, 0
	st16 r0, r1[r3]
	mov r0, r6
	stw r7, sp[3]
	mov r7, r2
	bl __misaligned_load
	stw r0, sp[21]
	ldw r0, sp[9]
	add r0, r0, 6
	ldc r2, 6
	ldw r1, sp[5]
	bl memcpy
	ldaw r0, sp[15]
	ldc r1, 12
	ld8u r1, r6[r1]
	mkmsk r2, 1
	ld8u r2, r0[r2]
	shl r2, r2, 8
	or r1, r2, r1
	zext r1, 16
	ldc r2, 129
	eq r5, r1, r2
	bl __misaligned_load
	mov r6, r0
	byterev r0, r9
	byterev r1, r7
	ldw r2, sp[3]
	sub r2, r8, r2
	sub r3, r4, 8
	lsu r11, r4, r3
	ldc r4, 0
	bt r11, .LBB0_33
	mov r4, r3
.LBB0_33:
	shr r9, r0, 16
	shr r8, r1, 16
	add r7, r10, r2
	ldw r0, sp[8]
	ldw r1, sp[9]
	ldc r2, 12
	bl __memcpy_4
	bt r5, .LBB0_35
	ldc r6, 0
.LBB0_35:
	ldw r10, sp[8]
	stw r6, r10[3]
	ldc r0, 16
	st8 r5, r10[r0]
	ldc r0, 17
	add r0, r10, r0
	ldw r1, sp[1]
	bl __misaligned_store
	ldc r0, 21
	add r0, r10, r0
	ldw r1, sp[4]
	bl __misaligned_store
	ldc r0, 26
	add r0, r10, r0
	ldc r1, 0
	st16 r9, r0[r1]
	ldaw r0, r10[7]
	st16 r8, r0[r1]
	ldc r0, 30
	ldw r1, sp[2]
	st8 r1, r10[r0]
	mkmsk r0, 5
	ldw r1, sp[6]
	st8 r1, r10[r0]
	stw r7, r10[8]
	stw r4, r10[9]
	ldc r0, 40
	mkmsk r1, 1
	st8 r1, r10[r0]
	bu .LBB0_36
.LBB0_30:
	ldc r0, 0
	ldw r2, sp[8]
	st8 r0, r2[r0]
	ldc r1, 40
	st8 r0, r2[r1]
	bu .LBB0_36
	.cc_bottom _ZN4padl3rtp15parse_udp_frameENSt3__14spanIKhLj4294967295EEE.function
.Lfunc_end0:
	.size	_ZN4padl3rtp15parse_udp_frameENSt3__14spanIKhLj4294967295EEE, .Lfunc_end0-_ZN4padl3rtp15parse_udp_frameENSt3__14spanIKhLj4294967295EEE

	.globl	_ZN4padl3rtp15parse_rtp_frameENSt3__14spanIKhLj4294967295EEE
	.p2align	2
	.type	_ZN4padl3rtp15parse_rtp_frameENSt3__14spanIKhLj4294967295EEE,@function
	.cc_top _ZN4padl3rtp15parse_rtp_frameENSt3__14spanIKhLj4294967295EEE.function,_ZN4padl3rtp15parse_rtp_frameENSt3__14spanIKhLj4294967295EEE
	.p2align 2
_ZN4padl3rtp15parse_rtp_frameENSt3__14spanIKhLj4294967295EEE:
	ENTSP_lu6 28
	stw r4, sp[27]
	stw r5, sp[26]
	stw r6, sp[25]
	stw r7, sp[24]
	mov r4, r0
	ldw r0, r1[1]
	stw r0, sp[2]
	ldw r1, r1[0]
	stw r1, sp[1]
	stw r1, sp[11]
	stw r0, sp[12]
	ldaw r5, sp[13]
	ldaw r1, sp[11]
	mov r0, r5
	bl _ZN4padl3rtp15parse_udp_frameENSt3__14spanIKhLj4294967295EEE
	ldc r0, 40
	ld8u r0, r5[r0]
	bf r0, .LBB1_1
	ldw r7, sp[22]
	ldw r6, sp[21]
	stw r7, sp[4]
	stw r6, sp[3]
	ldaw r5, sp[5]
	ldaw r1, sp[3]
	mov r0, r5
	bl _ZN4padl3rtp9parse_rtpENSt3__14spanIKhLj4294967295EEE
	ldc r0, 20
	ld8u r0, r5[r0]
	bf r0, .LBB1_1
	ldaw r1, sp[13]
	ldc r2, 32
	mov r0, r4
	bl __memcpy_4
	ldaw r0, r4[10]
	ldaw r1, sp[5]
	ldc r2, 20
	bl __memcpy_4
	stw r7, r4[9]
	stw r6, r4[8]
	mkmsk r0, 1
	bu .LBB1_4
.LBB1_1:
	ldc r0, 0
	st8 r0, r4[r0]
.LBB1_4:
	ldc r1, 60
	st8 r0, r4[r1]
	ldw r7, sp[24]
	ldw r6, sp[25]
	ldw r5, sp[26]
	ldw r4, sp[27]
	retsp 28
	.cc_bottom _ZN4padl3rtp15parse_rtp_frameENSt3__14spanIKhLj4294967295EEE.function
.Lfunc_end1:
	.size	_ZN4padl3rtp15parse_rtp_frameENSt3__14spanIKhLj4294967295EEE, .Lfunc_end1-_ZN4padl3rtp15parse_rtp_frameENSt3__14spanIKhLj4294967295EEE

	.globl	_ZN4padl3rtp27serialize_rtp_frame_headersERKNS0_15FrameAddressingERKNS0_9RtpHeaderEjNSt3__14spanIhLj4294967295EEE
	.p2align	2
	.type	_ZN4padl3rtp27serialize_rtp_frame_headersERKNS0_15FrameAddressingERKNS0_9RtpHeaderEjNSt3__14spanIhLj4294967295EEE,@function
	.cc_top _ZN4padl3rtp27serialize_rtp_frame_headersERKNS0_15FrameAddressingERKNS0_9RtpHeaderEjNSt3__14spanIhLj4294967295EEE.function,_ZN4padl3rtp27serialize_rtp_frame_headersERKNS0_15FrameAddressingERKNS0_9RtpHeaderEjNSt3__14spanIhLj4294967295EEE
	.p2align 2
_ZN4padl3rtp27serialize_rtp_frame_headersERKNS0_15FrameAddressingERKNS0_9RtpHeaderEjNSt3__14spanIhLj4294967295EEE:
	ENTSP_lu6 22
	stw r4, sp[21]
	stw r5, sp[20]
	stw r6, sp[19]
	stw r7, sp[18]
	stw r8, sp[17]
	stw r9, sp[16]
	stw r10, sp[15]
	mov r5, r3
	mov r4, r0
	ldw r0, sp[23]
	ldw r3, r0[0]
	stw r3, sp[2]
	ldw r0, r0[1]
	stw r0, sp[3]
	ldc r0, 65496
	lsu r0, r5, r0
	bf r0, .LBB2_1
	stw r2, sp[1]
	ldaw r0, sp[2]
	ldw r6, r0[1]
	ldw r10, r0[0]
	stw r10, sp[8]
	ldc r9, 0
	stw r9, sp[9]
	stw r10, sp[10]
	stw r6, sp[11]
	ldaw r7, sp[8]
	stw r7, sp[12]
	stw r9, sp[13]
	mov r8, r1
	bl _ZNSt3__115system_categoryEv
	stw r0, sp[14]
	ldaw r2, r5[3]
	mov r0, r7
	mov r1, r8
	bl _ZN4padl3rtp12_GLOBAL__N_118append_udp_headersERN9statusbar33BufferSerializerBuilderWithBufferERKNS0_15FrameAddressingEj
	bf r0, .LBB2_3
	ldw r0, sp[12]
	ldw r8, r0[1]
	sub r0, r6, r8
	add r1, r10, r8
	stw r1, sp[4]
	stw r0, sp[5]
	ldaw r7, sp[6]
	ldaw r3, sp[4]
	mov r0, r7
	ldw r1, sp[1]
	mov r2, r5
	bl _ZN4padl3rtp20serialize_rtp_headerERKNS0_9RtpHeaderEjNSt3__14spanIhLj4294967295EEE
	ldc r0, 4
	ld8u r1, r7[r0]
	eq r1, r1, 1
	bf r1, .LBB2_6
	ldw r1, sp[6]
	add r1, r1, r8
	stw r1, r4[0]
	mkmsk r9, 1
	bu .LBB2_7
.LBB2_1:
	ldc r0, 0
	st8 r0, r4[r0]
	ldc r1, 4
	st8 r0, r4[r1]
	bu .LBB2_8
.LBB2_3:
	st8 r9, r4[r9]
	ldc r0, 4
	bu .LBB2_7
.LBB2_6:
	st8 r9, r4[r9]
.LBB2_7:
	st8 r9, r4[r0]
.LBB2_8:
	ldw r10, sp[15]
	ldw r9, sp[16]
	ldw r8, sp[17]
	ldw r7, sp[18]
	ldw r6, sp[19]
	ldw r5, sp[20]
	ldw r4, sp[21]
	retsp 22
	.cc_bottom _ZN4padl3rtp27serialize_rtp_frame_headersERKNS0_15FrameAddressingERKNS0_9RtpHeaderEjNSt3__14spanIhLj4294967295EEE.function
.Lfunc_end2:
	.size	_ZN4padl3rtp27serialize_rtp_frame_headersERKNS0_15FrameAddressingERKNS0_9RtpHeaderEjNSt3__14spanIhLj4294967295EEE, .Lfunc_end2-_ZN4padl3rtp27serialize_rtp_frame_headersERKNS0_15FrameAddressingERKNS0_9RtpHeaderEjNSt3__14spanIhLj4294967295EEE

	.section	.cp.rodata.cst4,"aMc",@progbits,4
	.p2align	2
.LCPI3_0:
	.long	4194304
	.text
	.p2align	2
	.type	_ZN4padl3rtp12_GLOBAL__N_118append_udp_headersERN9statusbar33BufferSerializerBuilderWithBufferERKNS0_15FrameAddressingEj,@function
	.cc_top _ZN4padl3rtp12_GLOBAL__N_118append_udp_headersERN9statusbar33BufferSerializerBuilderWithBufferERKNS0_15FrameAddressingEj.function,_ZN4padl3rtp12_GLOBAL__N_118append_udp_headersERN9statusbar33BufferSerializerBuilderWithBufferERKNS0_15FrameAddressingEj
	.p2align 2
_ZN4padl3rtp12_GLOBAL__N_118append_udp_headersERN9statusbar33BufferSerializerBuilderWithBufferERKNS0_15FrameAddressingEj:
	ENTSP_lu6 20
	stw r4, sp[19]
	stw r5, sp[18]
	stw r6, sp[17]
	stw r7, sp[16]
	stw r8, sp[15]
	stw r9, sp[14]
	stw r10, sp[13]
	mov r5, r2
	mov r6, r1
	mov r4, r0
	ldaw r0, sp[6]
	add r7, r0, 6
	ldaw r8, sp[10]
	ldc r0, 4
	ld8u r0, r6[r0]
	ldc r1, 5
	ld8u r1, r6[r1]
	shl r1, r1, 8
	or r0, r1, r0
	ldaw r1, sp[7]
	ldc r10, 0
	st16 r0, r1[r10]
	mov r0, r6
	bl __misaligned_load
	stw r0, sp[6]
	add r1, r6, 6
	ldc r2, 6
	mov r0, r7
	bl memcpy
	ldc r0, 16
	ld8u r1, r6[r0]
	ldc r0, 14
	bt r1, .LBB3_1
	mov r1, r10
	bu .LBB3_3
.LBB3_1:
	ldaw r1, r6[3]
	add r2, r6, r0
	ld16s r2, r2[r10]
	shl r2, r2, 16
	ld16s r1, r1[r10]
	zext r1, 16
	or r1, r1, r2
.LBB3_3:
	stw r1, sp[9]
	ldc r9, 8
	st16 r9, r8[r10]
	ldw r2, r4[5]
	bt r2, .LBB3_11
	zext r1, 16
	ldc r2, 129
	eq r1, r1, r2
	bf r1, .LBB3_6
	ldc r0, 18
.LBB3_6:
	ldw r1, r4[4]
	ldw r3, r1[3]
	ldw r2, r1[1]
	sub r3, r3, r2
	lsu r3, r3, r0
	bf r3, .LBB3_8
	ldaw r0, sp[1]
	mkmsk r1, 1
	bl _ZN9statusbar15make_error_codeENS_11BufferErrorE
	ldw r0, sp[1]
	ldw r1, sp[2]
	stw r1, r4[6]
	stw r0, r4[5]
	bu .LBB3_11
.LBB3_8:
	ldw r1, r1[2]
	add r1, r1, r2
	stw r1, sp[1]
	stw r0, sp[2]
	ldaw r0, sp[1]
	ldaw r1, sp[6]
	bl _ZN9statusbar4ieee15store_uncheckedENSt3__14spanIhLj4294967295EEERKNS0_13EthernetFrameE
	ldw r1, r4[4]
	ldw r2, r1[2]
	ldw r3, r1[1]
	add r0, r0, r3
	mkmsk r3, 32
	eq r3, r0, r3
	bf r3, .LBB3_10
	ldw r0, r1[3]
.LBB3_10:
	stw r2, r1[0]
	stw r0, r1[1]
.LBB3_11:
	ldc r0, 30
	ld8u r0, r6[r0]
	ldc r8, 0
	ldaw r7, sp[1]
	ldc r1, 69
	st8 r1, r7[r8]
	mkmsk r1, 1
	or r1, r7, r1
	ldaw r2, r5[7]
	ldc r3, 2
	or r3, r7, r3
	byterev r2, r2
	shr r2, r2, 16
	st16 r2, r3[r8]
	ldw r2, cp[.LCPI3_0]
	stw r2, sp[2]
	st8 r0, r7[r9]
	ldc r0, 9
	ldc r2, 17
	st8 r2, r7[r0]
	add r0, r7, 10
	st16 r8, r0[r8]
	mkmsk r0, 5
	ld8u r0, r6[r0]
	shl r0, r0, 2
	st8 r0, r1[r8]
	add r0, r6, r2
	bl __misaligned_load
	stw r0, sp[4]
	ldc r0, 21
	add r0, r6, r0
	bl __misaligned_load
	stw r0, sp[5]
	mov r0, r7
	bl _ZN9statusbar2ip20update_ipv4_checksumERNS0_10IPv4HeaderE
	ldw r0, r4[5]
	bt r0, .LBB3_17
	ldw r0, r4[4]
	ldw r2, r0[3]
	ldw r1, r0[1]
	sub r2, r2, r1
	ldc r3, 19
	lsu r2, r3, r2
	bt r2, .LBB3_14
	ldaw r0, sp[11]
	mkmsk r1, 1
	bl _ZN9statusbar15make_error_codeENS_11BufferErrorE
	ldw r0, sp[11]
	ldw r1, sp[12]
	stw r1, r4[6]
	stw r0, r4[5]
.LBB3_17:
	bt r0, .LBB3_23
.LBB3_18:
	ldw r0, r4[4]
	ldw r1, r0[3]
	ldw r2, r0[1]
	sub r1, r1, r2
	mkmsk r3, 3
	lsu r1, r3, r1
	bt r1, .LBB3_20
	ldaw r0, sp[11]
	mkmsk r1, 1
	bl _ZN9statusbar15make_error_codeENS_11BufferErrorE
	ldw r0, sp[11]
	ldw r1, sp[12]
	stw r1, r4[6]
	stw r0, r4[5]
	bu .LBB3_23
.LBB3_14:
	ldw r0, r0[2]
	add r0, r0, r1
	ldaw r1, sp[1]
	ldc r2, 20
	bl memcpy
	ldw r0, r4[4]
	ldw r1, r0[2]
	ldw r2, r0[1]
	ldaw r2, r2[5]
	mkmsk r3, 32
	eq r3, r2, r3
	bf r3, .LBB3_16
	ldw r2, r0[3]
.LBB3_16:
	stw r1, r0[0]
	stw r2, r0[1]
	ldw r0, r4[5]
	bt r0, .LBB3_23
	bu .LBB3_18
.LBB3_20:
	ldc r1, 26
	add r1, r6, r1
	ld16s r1, r1[r8]
	ldaw r3, r6[7]
	ld16s r3, r3[r8]
	byterev r1, r1
	shr r11, r1, 16
	byterev r1, r3
	shr r3, r1, 16
	add r1, r5, 8
	byterev r1, r1
	shr r1, r1, 16
	ldw r0, r0[2]
	add r5, r0, r2
	shl r0, r3, 16
	or r6, r0, r11
	add r0, r5, 4
	bl __misaligned_store
	mov r0, r5
	mov r1, r6
	bl __misaligned_store
	ldw r0, r4[4]
	ldw r1, r0[2]
	ldw r2, r0[1]
	add r2, r2, 8
	mkmsk r3, 32
	eq r3, r2, r3
	bf r3, .LBB3_22
	ldw r2, r0[3]
.LBB3_22:
	stw r1, r0[0]
	stw r2, r0[1]
	ldw r0, r4[5]
.LBB3_23:
	eq r0, r0, 0
	ldw r10, sp[13]
	ldw r9, sp[14]
	ldw r8, sp[15]
	ldw r7, sp[16]
	ldw r6, sp[17]
	ldw r5, sp[18]
	ldw r4, sp[19]
	retsp 20
	.cc_bottom _ZN4padl3rtp12_GLOBAL__N_118append_udp_headersERN9statusbar33BufferSerializerBuilderWithBufferERKNS0_15FrameAddressingEj.function
.Lfunc_end3:
	.size	_ZN4padl3rtp12_GLOBAL__N_118append_udp_headersERN9statusbar33BufferSerializerBuilderWithBufferERKNS0_15FrameAddressingEj, .Lfunc_end3-_ZN4padl3rtp12_GLOBAL__N_118append_udp_headersERN9statusbar33BufferSerializerBuilderWithBufferERKNS0_15FrameAddressingEj

	.globl	_ZN4padl3rtp19serialize_rtp_frameERKNS0_15FrameAddressingERKNS0_9RtpHeaderENSt3__14spanIKhLj4294967295EEENS8_IhLj4294967295EEE
	.p2align	2
	.type	_ZN4padl3rtp19serialize_rtp_frameERKNS0_15FrameAddressingERKNS0_9RtpHeaderENSt3__14spanIKhLj4294967295EEENS8_IhLj4294967295EEE,@function
	.cc_top _ZN4padl3rtp19serialize_rtp_frameERKNS0_15FrameAddressingERKNS0_9RtpHeaderENSt3__14spanIKhLj4294967295EEENS8_IhLj4294967295EEE.function,_ZN4padl3rtp19serialize_rtp_frameERKNS0_15FrameAddressingERKNS0_9RtpHeaderENSt3__14spanIKhLj4294967295EEENS8_IhLj4294967295EEE
	.p2align 2
_ZN4padl3rtp19serialize_rtp_frameERKNS0_15FrameAddressingERKNS0_9RtpHeaderENSt3__14spanIKhLj4294967295EEENS8_IhLj4294967295EEE:
	ENTSP_lu6 24
	stw r4, sp[22]
	stw r5, sp[21]
	stw r6, sp[20]
	stw r7, sp[19]
	stw r8, sp[18]
	stw r9, sp[17]
	stw r10, sp[16]
	mov r6, r2
	mov r4, r0
	ldw r0, sp[25]
	ldw r9, r0[1]
	stw r9, sp[2]
	ldw r10, r0[0]
	stw r10, sp[1]
	ldw r0, r3[0]
	stw r0, sp[3]
	ldw r5, r3[1]
	stw r5, sp[4]
	ldc r0, 65495
	lsu r0, r0, r5
	ldc r7, 4
	bt r0, .LBB4_4
	stw r10, sp[9]
	ldc r0, 0
	stw r0, sp[10]
	stw r10, sp[11]
	stw r9, sp[12]
	ldaw r7, sp[9]
	stw r7, sp[13]
	stw r0, sp[14]
	mov r8, r1
	bl _ZNSt3__115system_categoryEv
	stw r0, sp[15]
	ldaw r2, r5[3]
	mov r0, r7
	mov r1, r8
	bl _ZN4padl3rtp12_GLOBAL__N_118append_udp_headersERN9statusbar33BufferSerializerBuilderWithBufferERKNS0_15FrameAddressingEj
	bf r0, .LBB4_3
	ldw r0, sp[13]
	ldw r8, r0[1]
	sub r0, r9, r8
	add r1, r10, r8
	stw r1, sp[5]
	stw r0, sp[6]
	ldaw r7, sp[7]
	ldaw r3, sp[5]
	mov r0, r7
	mov r1, r6
	mov r2, r5
	bl _ZN4padl3rtp20serialize_rtp_headerERKNS0_9RtpHeaderEjNSt3__14spanIhLj4294967295EEE
	ldc r0, 4
	mov r1, r0
	ld8u r0, r7[r1]
	mov r7, r1
	bf r0, .LBB4_3
	ldw r0, sp[7]
	add r6, r0, r8
	bf r5, .LBB4_7
	ldaw r0, sp[3]
	ldw r1, r0[0]
	add r0, r10, r6
	mov r2, r5
	bl memmove
.LBB4_7:
	add r0, r6, r5
	stw r0, r4[0]
	mkmsk r0, 1
	bu .LBB4_8
.LBB4_3:
	ldc r7, 4
.LBB4_4:
	ldc r0, 0
	st8 r0, r4[r0]
.LBB4_8:
	st8 r0, r4[r7]
	ldw r10, sp[16]
	ldw r9, sp[17]
	ldw r8, sp[18]
	ldw r7, sp[19]
	ldw r6, sp[20]
	ldw r5, sp[21]
	ldw r4, sp[22]
	retsp 24
	.cc_bottom _ZN4padl3rtp19serialize_rtp_frameERKNS0_15FrameAddressingERKNS0_9RtpHeaderENSt3__14spanIKhLj4294967295EEENS8_IhLj4294967295EEE.function
.Lfunc_end4:
	.size	_ZN4padl3rtp19serialize_rtp_frameERKNS0_15FrameAddressingERKNS0_9RtpHeaderENSt3__14spanIKhLj4294967295EEENS8_IhLj4294967295EEE, .Lfunc_end4-_ZN4padl3rtp19serialize_rtp_frameERKNS0_15FrameAddressingERKNS0_9RtpHeaderENSt3__14spanIKhLj4294967295EEENS8_IhLj4294967295EEE

	.globl	_ZN4padl3rtp21frame_header_templateERKNS0_15FrameAddressingEhj
	.p2align	2
	.type	_ZN4padl3rtp21frame_header_templateERKNS0_15FrameAddressingEhj,@function
	.cc_top _ZN4padl3rtp21frame_header_templateERKNS0_15FrameAddressingEhj.function,_ZN4padl3rtp21frame_header_templateERKNS0_15FrameAddressingEhj
	.p2align 2
_ZN4padl3rtp21frame_header_templateERKNS0_15FrameAddressingEhj:
	ENTSP_lu6 60
	stw r4, sp[59]
	stw r5, sp[58]
	stw r6, sp[57]
	stw r7, sp[56]
	stw r8, sp[55]
	stw r9, sp[54]
	stw r10, sp[53]
	mov r9, r3
	mov r7, r2
	mov r6, r1
	mov r4, r0
	ldaw r10, sp[8]
	ldc r5, 0
	ldc r8, 58
	mov r0, r10
	mov r1, r5
	mov r2, r8
	bl memset
	ldaw r0, sp[23]
	stw r5, r0[1]
	stw r5, r0[2]
	stw r5, r0[3]
	stw r5, sp[23]
	stw r10, sp[1]
	stw r5, sp[2]
	stw r10, sp[3]
	stw r8, sp[4]
	ldaw r0, sp[1]
	stw r0, sp[5]
	stw r5, sp[6]
	bl _ZNSt3__115system_categoryEv
	stw r0, sp[7]
	ldc r0, 65495
	lsu r0, r0, r9
	bt r0, .LBB5_2
	ldaw r2, r9[3]
	ldaw r0, sp[1]
	mov r1, r6
	bl _ZN4padl3rtp12_GLOBAL__N_118append_udp_headersERN9statusbar33BufferSerializerBuilderWithBufferERKNS0_15FrameAddressingEj
	bf r0, .LBB5_2
	ldaw r9, sp[27]
	ldaw r1, sp[8]
	ldc r6, 76
	mov r0, r9
	mov r2, r6
	bl __memcpy_4
	ldw r0, sp[5]
	ldw r10, r0[1]
	mkmsk r0, 1
	ldaw r1, sp[50]
	or r0, r1, r0
	ldc r2, 2
	or r2, r1, r2
	ldc r3, 128
	st8 r3, r1[r5]
	zext r7, 7
	st8 r7, r0[r5]
	st16 r5, r2[r5]
	stw r5, sp[51]
	stw r5, sp[52]
	sub r0, r8, r10
	add r2, r9, r10
	stw r2, sp[46]
	stw r0, sp[47]
	ldaw r7, sp[48]
	ldaw r3, sp[46]
	mov r0, r7
	mov r2, r5
	bl _ZN4padl3rtp20serialize_rtp_headerERKNS0_9RtpHeaderEjNSt3__14spanIhLj4294967295EEE
	ldc r0, 4
	ld8u r0, r7[r0]
	bf r0, .LBB5_4
	ldaw r1, sp[27]
	ldc r5, 60
	mov r0, r4
	mov r2, r5
	bl __memcpy_4
	ldaw r0, r10[3]
	add r1, r10, 2
	add r2, r10, 4
	add r3, r10, 8
	add r11, r4, r5
	stw r0, r11[0]
	ldc r0, 64
	add r0, r4, r0
	stw r1, r0[0]
	ldc r0, 68
	add r0, r4, r0
	stw r2, r0[0]
	ldc r0, 72
	add r0, r4, r0
	stw r3, r0[0]
	mkmsk r5, 1
	bu .LBB5_6
.LBB5_2:
	st8 r5, r4[r5]
	ldc r0, 76
	st8 r5, r4[r0]
	bu .LBB5_7
.LBB5_4:
	st8 r5, r4[r5]
.LBB5_6:
	st8 r5, r4[r6]
.LBB5_7:
	ldw r10, sp[53]
	ldw r9, sp[54]
	ldw r8, sp[55]
	ldw r7, sp[56]
	ldw r6, sp[57]
	ldw r5, sp[58]
	ldw r4, sp[59]
	retsp 60
	.cc_bottom _ZN4padl3rtp21frame_header_templateERKNS0_15FrameAddressingEhj.function
.Lfunc_end5:
	.size	_ZN4padl3rtp21frame_header_templateERKNS0_15FrameAddressingEhj, .Lfunc_end5-_ZN4padl3rtp21frame_header_templateERKNS0_15FrameAddressingEhj

	.globl	_ZNK4padl3rtp19FrameHeaderTemplate5writeEtmmNSt3__14spanIhLj4294967295EEE
	.p2align	2
	.type	_ZNK4padl3rtp19FrameHeaderTemplate5writeEtmmNSt3__14spanIhLj4294967295EEE,@function
	.cc_top _ZNK4padl3rtp19FrameHeaderTemplate5writeEtmmNSt3__14spanIhLj4294967295EEE.function,_ZNK4padl3rtp19FrameHeaderTemplate5writeEtmmNSt3__14spanIhLj4294967295EEE
	.p2align 2
_ZNK4padl3rtp19FrameHeaderTemplate5writeEtmmNSt3__14spanIhLj4294967295EEE:
	ENTSP_lu6 10
	stw r4, sp[8]
	stw r5, sp[7]
	stw r6, sp[6]
	stw r7, sp[5]
	stw r8, sp[4]
	stw r9, sp[3]
	mov r4, r3
	mov r5, r0
	ldw r0, sp[11]
	ldw r11, r0[1]
	stw r11, sp[2]
	ldw r0, r0[0]
	stw r0, sp[1]
	ldc r0, 60
	add r0, r5, r0
	ldw r3, r0[0]
	lsu r7, r11, r3
	bt r7, .LBB6_6
	ldaw r0, sp[1]
	ldw r11, r0[1]
	lsu r6, r3, r11
	bt r6, .LBB6_3
	mov r3, r11
.LBB6_3:
	ldw r6, r0[0]
	bf r3, .LBB6_5
	mov r0, r6
	mov r8, r1
	mov r1, r5
	mov r9, r2
	mov r2, r3
	bl memcpy
	mov r1, r8
	mov r2, r9
.LBB6_5:
	ldc r0, 64
	add r0, r5, r0
	ldw r0, r0[0]
	add r3, r6, r0
	byterev r1, r1
	shr r11, r1, 16
	st8 r11, r6[r0]
	shr r0, r1, 24
	mkmsk r1, 1
	st8 r0, r3[r1]
	ldc r0, 68
	add r0, r5, r0
	ldw r0, r0[0]
	add r0, r6, r0
	byterev r1, r2
	bl __misaligned_store
	ldc r0, 72
	add r0, r5, r0
	ldw r0, r0[0]
	add r0, r6, r0
	byterev r1, r4
	bl __misaligned_store
.LBB6_6:
	eq r0, r7, 0
	ldw r9, sp[3]
	ldw r8, sp[4]
	ldw r7, sp[5]
	ldw r6, sp[6]
	ldw r5, sp[7]
	ldw r4, sp[8]
	retsp 10
	.cc_bottom _ZNK4padl3rtp19FrameHeaderTemplate5writeEtmmNSt3__14spanIhLj4294967295EEE.function
.Lfunc_end6:
	.size	_ZNK4padl3rtp19FrameHeaderTemplate5writeEtmmNSt3__14spanIhLj4294967295EEE, .Lfunc_end6-_ZNK4padl3rtp19FrameHeaderTemplate5writeEtmmNSt3__14spanIhLj4294967295EEE

	.globl	_ZN4padl3rtp15parse_udp_frameENSt3__14spanIKhLj4294967295EEE.nstackwords
	.weak	_ZN4padl3rtp15parse_udp_frameENSt3__14spanIKhLj4294967295EEE.nstackwords
	.set	_ZN4padl3rtp15parse_udp_frameENSt3__14spanIKhLj4294967295EEE.nstackwords,((_ZN9statusbar15make_error_codeENS_11BufferErrorE.nstackwords $M _ZN9statusbar4ieee14load_uncheckedENSt3__14spanIKhLj4294967295EEEPNS0_13EthernetFrameE.nstackwords $M _ZN9statusbar4ieee8can_loadENSt3__14spanIKhLj4294967295EEEPKNS0_13EthernetFrameE.nstackwords $M __memcpy_4.nstackwords $M __misaligned_load.nstackwords $M __misaligned_store.nstackwords $M memcpy.nstackwords $M memset.nstackwords) + 32)
	.globl	_ZN4padl3rtp15parse_udp_frameENSt3__14spanIKhLj4294967295EEE.maxcores
	.weak	_ZN4padl3rtp15parse_udp_frameENSt3__14spanIKhLj4294967295EEE.maxcores
	.set	_ZN4padl3rtp15parse_udp_frameENSt3__14spanIKhLj4294967295EEE.maxcores,_ZN9statusbar15make_error_codeENS_11BufferErrorE.maxcores $M _ZN9statusbar4ieee14load_uncheckedENSt3__14spanIKhLj4294967295EEEPNS0_13EthernetFrameE.maxcores $M _ZN9statusbar4ieee8can_loadENSt3__14spanIKhLj4294967295EEEPKNS0_13EthernetFrameE.maxcores $M __memcpy_4.maxcores $M __misaligned_load.maxcores $M __misaligned_store.maxcores $M memcpy.maxcores $M memset.maxcores $M 1
	.globl	_ZN4padl3rtp15parse_udp_frameENSt3__14spanIKhLj4294967295EEE.maxtimers
	.weak	_ZN4padl3rtp15parse_udp_frameENSt3__14spanIKhLj4294967295EEE.maxtimers
	.set	_ZN4padl3rtp15parse_udp_frameENSt3__14spanIKhLj4294967295EEE.maxtimers,_ZN9statusbar15make_error_codeENS_11BufferErrorE.maxtimers $M _ZN9statusbar4ieee14load_uncheckedENSt3__14spanIKhLj4294967295EEEPNS0_13EthernetFrameE.maxtimers $M _ZN9statusbar4ieee8can_loadENSt3__14spanIKhLj4294967295EEEPKNS0_13EthernetFrameE.maxtimers $M __memcpy_4.maxtimers $M __misaligned_load.maxtimers $M __misaligned_store.maxtimers $M memcpy.maxtimers $M memset.maxtimers $M 0
	.globl	_ZN4padl3rtp15parse_udp_frameENSt3__14spanIKhLj4294967295EEE.maxchanends
	.weak	_ZN4padl3rtp15parse_udp_frameENSt3__14spanIKhLj4294967295EEE.maxchanends
	.set	_ZN4padl3rtp15parse_udp_frameENSt3__14spanIKhLj4294967295EEE.maxchanends,_ZN9statusbar15make_error_codeENS_11BufferErrorE.maxchanends $M _ZN9statusbar4ieee14load_uncheckedENSt3__14spanIKhLj4294967295EEEPNS0_13EthernetFrameE.maxchanends $M _ZN9statusbar4ieee8can_loadENSt3__14spanIKhLj4294967295EEEPKNS0_13EthernetFrameE.maxchanends $M __memcpy_4.maxchanends $M __misaligned_load.maxchanends $M __misaligned_store.maxchanends $M memcpy.maxchanends $M memset.maxchanends $M 0
	.globl	_ZN4padl3rtp15parse_rtp_frameENSt3__14spanIKhLj4294967295EEE.nstackwords
	.weak	_ZN4padl3rtp15parse_rtp_frameENSt3__14spanIKhLj4294967295EEE.nstackwords
	.set	_ZN4padl3rtp15parse_rtp_frameENSt3__14spanIKhLj4294967295EEE.nstackwords,((_ZN4padl3rtp15parse_udp_frameENSt3__14spanIKhLj4294967295EEE.nstackwords $M _ZN4padl3rtp9parse_rtpENSt3__14spanIKhLj4294967295EEE.nstackwords $M __memcpy_4.nstackwords) + 28)
	.globl	_ZN4padl3rtp15parse_rtp_frameENSt3__14spanIKhLj4294967295EEE.maxcores
	.weak	_ZN4padl3rtp15parse_rtp_frameENSt3__14spanIKhLj4294967295EEE.maxcores
	.set	_ZN4padl3rtp15parse_rtp_frameENSt3__14spanIKhLj4294967295EEE.maxcores,_ZN4padl3rtp15parse_udp_frameENSt3__14spanIKhLj4294967295EEE.maxcores $M _ZN4padl3rtp9parse_rtpENSt3__14spanIKhLj4294967295EEE.maxcores $M __memcpy_4.maxcores $M 1
	.globl	_ZN4padl3rtp15parse_rtp_frameENSt3__14spanIKhLj4294967295EEE.maxtimers
	.weak	_ZN4padl3rtp15parse_rtp_frameENSt3__14spanIKhLj4294967295EEE.maxtimers
	.set	_ZN4padl3rtp15parse_rtp_frameENSt3__14spanIKhLj4294967295EEE.maxtimers,_ZN4padl3rtp15parse_udp_frameENSt3__14spanIKhLj4294967295EEE.maxtimers $M _ZN4padl3rtp9parse_rtpENSt3__14spanIKhLj4294967295EEE.maxtimers $M __memcpy_4.maxtimers $M 0
	.globl	_ZN4padl3rtp15parse_rtp_frameENSt3__14spanIKhLj4294967295EEE.maxchanends
	.weak	_ZN4padl3rtp15parse_rtp_frameENSt3__14spanIKhLj4294967295EEE.maxchanends
	.set	_ZN4padl3rtp15parse_rtp_frameENSt3__14spanIKhLj4294967295EEE.maxchanends,_ZN4padl3rtp15parse_udp_frameENSt3__14spanIKhLj4294967295EEE.maxchanends $M _ZN4padl3rtp9parse_rtpENSt3__14spanIKhLj4294967295EEE.maxchanends $M __memcpy_4.maxchanends $M 0
	.globl	_ZN4padl3rtp27serialize_rtp_frame_headersERKNS0_15FrameAddressingERKNS0_9RtpHeaderEjNSt3__14spanIhLj4294967295EEE.nstackwords
	.weak	_ZN4padl3rtp27serialize_rtp_frame_headersERKNS0_15FrameAddressingERKNS0_9RtpHeaderEjNSt3__14spanIhLj4294967295EEE.nstackwords
	.set	_ZN4padl3rtp27serialize_rtp_frame_headersERKNS0_15FrameAddressingERKNS0_9RtpHeaderEjNSt3__14spanIhLj4294967295EEE.nstackwords,((_ZN4padl3rtp12_GLOBAL__N_118append_udp_headersERN9statusbar33BufferSerializerBuilderWithBufferERKNS0_15FrameAddressingEj.nstackwords $M _ZN4padl3rtp20serialize_rtp_headerERKNS0_9RtpHeaderEjNSt3__14spanIhLj4294967295EEE.nstackwords $M _ZNSt3__115system_categoryEv.nstackwords) + 22)
	.globl	_ZN4padl3rtp27serialize_rtp_frame_headersERKNS0_15FrameAddressingERKNS0_9RtpHeaderEjNSt3__14spanIhLj4294967295EEE.maxcores
	.weak	_ZN4padl3rtp27serialize_rtp_frame_headersERKNS0_15FrameAddressingERKNS0_9RtpHeaderEjNSt3__14spanIhLj4294967295EEE.maxcores
	.set	_ZN4padl3rtp27serialize_rtp_frame_headersERKNS0_15FrameAddressingERKNS0_9RtpHeaderEjNSt3__14spanIhLj4294967295EEE.maxcores,_ZN4padl3rtp12_GLOBAL__N_118append_udp_headersERN9statusbar33BufferSerializerBuilderWithBufferERKNS0_15FrameAddressingEj.maxcores $M _ZN4padl3rtp20serialize_rtp_headerERKNS0_9RtpHeaderEjNSt3__14spanIhLj4294967295EEE.maxcores $M _ZNSt3__115system_categoryEv.maxcores $M 1
	.globl	_ZN4padl3rtp27serialize_rtp_frame_headersERKNS0_15FrameAddressingERKNS0_9RtpHeaderEjNSt3__14spanIhLj4294967295EEE.maxtimers
	.weak	_ZN4padl3rtp27serialize_rtp_frame_headersERKNS0_15FrameAddressingERKNS0_9RtpHeaderEjNSt3__14spanIhLj4294967295EEE.maxtimers
	.set	_ZN4padl3rtp27serialize_rtp_frame_headersERKNS0_15FrameAddressingERKNS0_9RtpHeaderEjNSt3__14spanIhLj4294967295EEE.maxtimers,_ZN4padl3rtp12_GLOBAL__N_118append_udp_headersERN9statusbar33BufferSerializerBuilderWithBufferERKNS0_15FrameAddressingEj.maxtimers $M _ZN4padl3rtp20serialize_rtp_headerERKNS0_9RtpHeaderEjNSt3__14spanIhLj4294967295EEE.maxtimers $M _ZNSt3__115system_categoryEv.maxtimers $M 0
	.globl	_ZN4padl3rtp27serialize_rtp_frame_headersERKNS0_15FrameAddressingERKNS0_9RtpHeaderEjNSt3__14spanIhLj4294967295EEE.maxchanends
	.weak	_ZN4padl3rtp27serialize_rtp_frame_headersERKNS0_15FrameAddressingERKNS0_9RtpHeaderEjNSt3__14spanIhLj4294967295EEE.maxchanends
	.set	_ZN4padl3rtp27serialize_rtp_frame_headersERKNS0_15FrameAddressingERKNS0_9RtpHeaderEjNSt3__14spanIhLj4294967295EEE.maxchanends,_ZN4padl3rtp12_GLOBAL__N_118append_udp_headersERN9statusbar33BufferSerializerBuilderWithBufferERKNS0_15FrameAddressingEj.maxchanends $M _ZN4padl3rtp20serialize_rtp_headerERKNS0_9RtpHeaderEjNSt3__14spanIhLj4294967295EEE.maxchanends $M _ZNSt3__115system_categoryEv.maxchanends $M 0
	.globl	_ZN4padl3rtp12_GLOBAL__N_118append_udp_headersERN9statusbar33BufferSerializerBuilderWithBufferERKNS0_15FrameAddressingEj.nstackwords
	.weak	_ZN4padl3rtp12_GLOBAL__N_118append_udp_headersERN9statusbar33BufferSerializerBuilderWithBufferERKNS0_15FrameAddressingEj.nstackwords
	.set	_ZN4padl3rtp12_GLOBAL__N_118append_udp_headersERN9statusbar33BufferSerializerBuilderWithBufferERKNS0_15FrameAddressingEj.nstackwords,((_ZN9statusbar15make_error_codeENS_11BufferErrorE.nstackwords $M _ZN9statusbar2ip20update_ipv4_checksumERNS0_10IPv4HeaderE.nstackwords $M _ZN9statusbar4ieee15store_uncheckedENSt3__14spanIhLj4294967295EEERKNS0_13EthernetFrameE.nstackwords $M __misaligned_load.nstackwords $M __misaligned_store.nstackwords $M memcpy.nstackwords) + 20)
	.globl	_ZN4padl3rtp12_GLOBAL__N_118append_udp_headersERN9statusbar33BufferSerializerBuilderWithBufferERKNS0_15FrameAddressingEj.maxcores
	.weak	_ZN4padl3rtp12_GLOBAL__N_118append_udp_headersERN9statusbar33BufferSerializerBuilderWithBufferERKNS0_15FrameAddressingEj.maxcores
	.set	_ZN4padl3rtp12_GLOBAL__N_118append_udp_headersERN9statusbar33BufferSerializerBuilderWithBufferERKNS0_15FrameAddressingEj.maxcores,_ZN9statusbar15make_error_codeENS_11BufferErrorE.maxcores $M _ZN9statusbar2ip20update_ipv4_checksumERNS0_10IPv4HeaderE.maxcores $M _ZN9statusbar4ieee15store_uncheckedENSt3__14spanIhLj4294967295EEERKNS0_13EthernetFrameE.maxcores $M __misaligned_load.maxcores $M __misaligned_store.maxcores $M memcpy.maxcores $M 1
	.globl	_ZN4padl3rtp12_GLOBAL__N_118append_udp_headersERN9statusbar33BufferSerializerBuilderWithBufferERKNS0_15FrameAddressingEj.maxtimers
	.weak	_ZN4padl3rtp12_GLOBAL__N_118append_udp_headersERN9statusbar33BufferSerializerBuilderWithBufferERKNS0_15FrameAddressingEj.maxtimers
	.set	_ZN4padl3rtp12_GLOBAL__N_118append_udp_headersERN9statusbar33BufferSerializerBuilderWithBufferERKNS0_15FrameAddressingEj.maxtimers,_ZN9statusbar15make_error_codeENS_11BufferErrorE.maxtimers $M _ZN9statusbar2ip20update_ipv4_checksumERNS0_10IPv4HeaderE.maxtimers $M _ZN9statusbar4ieee15store_uncheckedENSt3__14spanIhLj4294967295EEERKNS0_13EthernetFrameE.maxtimers $M __misaligned_load.maxtimers $M __misaligned_store.maxtimers $M memcpy.maxtimers $M 0
	.globl	_ZN4padl3rtp12_GLOBAL__N_118append_udp_headersERN9statusbar33BufferSerializerBuilderWithBufferERKNS0_15FrameAddressingEj.maxchanends
	.weak	_ZN4padl3rtp12_GLOBAL__N_118append_udp_headersERN9statusbar33BufferSerializerBuilderWithBufferERKNS0_15FrameAddressingEj.maxchanends
	.set	_ZN4padl3rtp12_GLOBAL__N_118append_udp_headersERN9statusbar33BufferSerializerBuilderWithBufferERKNS0_15FrameAddressingEj.maxchanends,_ZN9statusbar15make_error_codeENS_11BufferErrorE.maxchanends $M _ZN9statusbar2ip20update_ipv4_checksumERNS0_10IPv4HeaderE.maxchanends $M _ZN9statusbar4ieee15store_uncheckedENSt3__14spanIhLj4294967295EEERKNS0_13EthernetFrameE.maxchanends $M __misaligned_load.maxchanends $M __misaligned_store.maxchanends $M memcpy.maxchanends $M 0
	.globl	_ZN4padl3rtp19serialize_rtp_frameERKNS0_15FrameAddressingERKNS0_9RtpHeaderENSt3__14spanIKhLj4294967295EEENS8_IhLj4294967295EEE.nstackwords
	.weak	_ZN4padl3rtp19serialize_rtp_frameERKNS0_15FrameAddressingERKNS0_9RtpHeaderENSt3__14spanIKhLj4294967295EEENS8_IhLj4294967295EEE.nstackwords
	.set	_ZN4padl3rtp19serialize_rtp_frameERKNS0_15FrameAddressingERKNS0_9RtpHeaderENSt3__14spanIKhLj4294967295EEENS8_IhLj4294967295EEE.nstackwords,((_ZN4padl3rtp12_GLOBAL__N_118append_udp_headersERN9statusbar33BufferSerializerBuilderWithBufferERKNS0_15FrameAddressingEj.nstackwords $M _ZN4padl3rtp20serialize_rtp_headerERKNS0_9RtpHeaderEjNSt3__14spanIhLj4294967295EEE.nstackwords $M _ZNSt3__115system_categoryEv.nstackwords $M memmove.nstackwords) + 24)
	.globl	_ZN4padl3rtp19serialize_rtp_frameERKNS0_15FrameAddressingERKNS0_9RtpHeaderENSt3__14spanIKhLj4294967295EEENS8_IhLj4294967295EEE.maxcores
	.weak	_ZN4padl3rtp19serialize_rtp_frameERKNS0_15FrameAddressingERKNS0_9RtpHeaderENSt3__14spanIKhLj4294967295EEENS8_IhLj4294967295EEE.maxcores
	.set	_ZN4padl3rtp19serialize_rtp_frameERKNS0_15FrameAddressingERKNS0_9RtpHeaderENSt3__14spanIKhLj4294967295EEENS8_IhLj4294967295EEE.maxcores,_ZN4padl3rtp12_GLOBAL__N_118append_udp_headersERN9statusbar33BufferSerializerBuilderWithBufferERKNS0_15FrameAddressingEj.maxcores $M _ZN4padl3rtp20serialize_rtp_headerERKNS0_9RtpHeaderEjNSt3__14spanIhLj4294967295EEE.maxcores $M _ZNSt3__115system_categoryEv.maxcores $M memmove.maxcores $M 1
	.globl	_ZN4padl3rtp19serialize_rtp_frameERKNS0_15FrameAddressingERKNS0_9RtpHeaderENSt3__14spanIKhLj4294967295EEENS8_IhLj4294967295EEE.maxtimers
	.weak	_ZN4padl3rtp19serialize_rtp_frameERKNS0_15FrameAddressingERKNS0_9RtpHeaderENSt3__14spanIKhLj4294967295EEENS8_IhLj4294967295EEE.maxtimers
	.set	_ZN4padl3rtp19serialize_rtp_frameERKNS0_15FrameAddressingERKNS0_9RtpHeaderENSt3__14spanIKhLj4294967295EEENS8_IhLj4294967295EEE.maxtimers,_ZN4padl3rtp12_GLOBAL__N_118append_udp_headersERN9statusbar33BufferSerializerBuilderWithBufferERKNS0_15FrameAddressingEj.maxtimers $M _ZN4padl3rtp20serialize_rtp_headerERKNS0_9RtpHeaderEjNSt3__14spanIhLj4294967295EEE.maxtimers $M _ZNSt3__115system_categoryEv.maxtimers $M memmove.maxtimers $M 0
	.globl	_ZN4padl3rtp19serialize_rtp_frameERKNS0_15FrameAddressingERKNS0_9RtpHeaderENSt3__14spanIKhLj4294967295EEENS8_IhLj4294967295EEE.maxchanends
	.weak	_ZN4padl3rtp19serialize_rtp_frameERKNS0_15FrameAddressingERKNS0_9RtpHeaderENSt3__14spanIKhLj4294967295EEENS8_IhLj4294967295EEE.maxchanends
	.set	_ZN4padl3rtp19serialize_rtp_frameERKNS0_15FrameAddressingERKNS0_9RtpHeaderENSt3__14spanIKhLj4294967295EEENS8_IhLj4294967295EEE.maxchanends,_ZN4padl3rtp12_GLOBAL__N_118append_udp_headersERN9statusbar33BufferSerializerBuilderWithBufferERKNS0_15FrameAddressingEj.maxchanends $M _ZN4padl3rtp20serialize_rtp_headerERKNS0_9RtpHeaderEjNSt3__14spanIhLj4294967295EEE.maxchanends $M _ZNSt3__115system_categoryEv.maxchanends $M memmove.maxchanends $M 0
	.globl	_ZN4padl3rtp21frame_header_templateERKNS0_15FrameAddressingEhj.nstackwords
	.weak	_ZN4padl3rtp21frame_header_templateERKNS0_15FrameAddressingEhj.nstackwords
	.set	_ZN4padl3rtp21frame_header_templateERKNS0_15FrameAddressingEhj.nstackwords,((_ZN4padl3rtp12_GLOBAL__N_118append_udp_headersERN9statusbar33BufferSerializerBuilderWithBufferERKNS0_15FrameAddressingEj.nstackwords $M _ZN4padl3rtp20serialize_rtp_headerERKNS0_9RtpHeaderEjNSt3__14spanIhLj4294967295EEE.nstackwords $M _ZNSt3__115system_categoryEv.nstackwords $M __memcpy_4.nstackwords $M memset.nstackwords) + 60)
	.globl	_ZN4padl3rtp21frame_header_templateERKNS0_15FrameAddressingEhj.maxcores
	.weak	_ZN4padl3rtp21frame_header_templateERKNS0_15FrameAddressingEhj.maxcores
	.set	_ZN4padl3rtp21frame_header_templateERKNS0_15FrameAddressingEhj.maxcores,_ZN4padl3rtp12_GLOBAL__N_118append_udp_headersERN9statusbar33BufferSerializerBuilderWithBufferERKNS0_15FrameAddressingEj.maxcores $M _ZN4padl3rtp20serialize_rtp_headerERKNS0_9RtpHeaderEjNSt3__14spanIhLj4294967295EEE.maxcores $M _ZNSt3__115system_categoryEv.maxcores $M __memcpy_4.maxcores $M memset.maxcores $M 1
	.globl	_ZN4padl3rtp21frame_header_templateERKNS0_15FrameAddressingEhj.maxtimers
	.weak	_ZN4padl3rtp21frame_header_templateERKNS0_15FrameAddressingEhj.maxtimers
	.set	_ZN4padl3rtp21frame_header_templateERKNS0_15FrameAddressingEhj.maxtimers,_ZN4padl3rtp12_GLOBAL__N_118append_udp_headersERN9statusbar33BufferSerializerBuilderWithBufferERKNS0_15FrameAddressingEj.maxtimers $M _ZN4padl3rtp20serialize_rtp_headerERKNS0_9RtpHeaderEjNSt3__14spanIhLj4294967295EEE.maxtimers $M _ZNSt3__115system_categoryEv.maxtimers $M __memcpy_4.maxtimers $M memset.maxtimers $M 0
	.globl	_ZN4padl3rtp21frame_header_templateERKNS0_15FrameAddressingEhj.maxchanends
	.weak	_ZN4padl3rtp21frame_header_templateERKNS0_15FrameAddressingEhj.maxchanends
	.set	_ZN4padl3rtp21frame_header_templateERKNS0_15FrameAddressingEhj.maxchanends,_ZN4padl3rtp12_GLOBAL__N_118append_udp_headersERN9statusbar33BufferSerializerBuilderWithBufferERKNS0_15FrameAddressingEj.maxchanends $M _ZN4padl3rtp20serialize_rtp_headerERKNS0_9RtpHeaderEjNSt3__14spanIhLj4294967295EEE.maxchanends $M _ZNSt3__115system_categoryEv.maxchanends $M __memcpy_4.maxchanends $M memset.maxchanends $M 0
	.globl	_ZNK4padl3rtp19FrameHeaderTemplate5writeEtmmNSt3__14spanIhLj4294967295EEE.nstackwords
	.weak	_ZNK4padl3rtp19FrameHeaderTemplate5writeEtmmNSt3__14spanIhLj4294967295EEE.nstackwords
	.set	_ZNK4padl3rtp19FrameHeaderTemplate5writeEtmmNSt3__14spanIhLj4294967295EEE.nstackwords,((__misaligned_store.nstackwords $M memcpy.nstackwords) + 10)
	.globl	_ZNK4padl3rtp19FrameHeaderTemplate5writeEtmmNSt3__14spanIhLj4294967295EEE.maxcores
	.weak	_ZNK4padl3rtp19FrameHeaderTemplate5writeEtmmNSt3__14spanIhLj4294967295EEE.maxcores
	.set	_ZNK4padl3rtp19FrameHeaderTemplate5writeEtmmNSt3__14spanIhLj4294967295EEE.maxcores,__misaligned_store.maxcores $M memcpy.maxcores $M 1
	.globl	_ZNK4padl3rtp19FrameHeaderTemplate5writeEtmmNSt3__14spanIhLj4294967295EEE.maxtimers
	.weak	_ZNK4padl3rtp19FrameHeaderTemplate5writeEtmmNSt3__14spanIhLj4294967295EEE.maxtimers
	.set	_ZNK4padl3rtp19FrameHeaderTemplate5writeEtmmNSt3__14spanIhLj4294967295EEE.maxtimers,__misaligned_store.maxtimers $M memcpy.maxtimers $M 0
	.globl	_ZNK4padl3rtp19FrameHeaderTemplate5writeEtmmNSt3__14spanIhLj4294967295EEE.maxchanends
	.weak	_ZNK4padl3rtp19FrameHeaderTemplate5writeEtmmNSt3__14spanIhLj4294967295EEE.maxchanends
	.set	_ZNK4padl3rtp19FrameHeaderTemplate5writeEtmmNSt3__14spanIhLj4294967295EEE.maxchanends,__misaligned_store.maxchanends $M memcpy.maxchanends $M 0
