	.issue_mode single
	.file	"aes67_stream.cpp"
	.section	.cp.rodata.cst4,"aMc",@progbits,4
	.p2align	2
.LCPI0_0:
	.long	33751296
.LCPI0_1:
	.long	65537
	.text
	.globl	aes67_core_receiver_init
	.p2align	2
	.type	aes67_core_receiver_init,@function
	.cc_top aes67_core_receiver_init.function,aes67_core_receiver_init
	.p2align 2
aes67_core_receiver_init:
	ENTSP_lu6 8
	stw r4, sp[7]
	stw r5, sp[6]
	stw r6, sp[5]
	stw r7, sp[4]
	stw r8, sp[3]
	stw r9, sp[2]
	stw r10, sp[1]
	mov r5, r1
	mov r4, r0
	ldc r0, 68
	ld8u r0, r5[r0]
	ldc r1, 4
	lsu r1, r0, r1
	bt r1, .LBB0_1
	mkmsk r0, 1
	bu .LBB0_3
.LBB0_1:
	shl r0, r0, 3
	ldw r1, cp[.LCPI0_0]
	shr r0, r1, r0
.LBB0_3:
	ldc r1, 64
	add r1, r5, r1
	ldc r6, 0
	ld16s r1, r1[r6]
	ldc r8, 48
	add r2, r5, r8
	ldw r2, r2[0]
	ldc r9, 56
	add r7, r5, r9
	ldw r3, r7[0]
	st8 r0, r4[r6]
	add r0, r4, 2
	st16 r1, r0[r6]
	stw r2, r4[1]
	stw r3, r4[2]
	ldc r0, 12
	st8 r6, r4[r0]
	ldaw r10, r4[4]
	ldc r0, 26
	st8 r6, r4[r0]
	ldc r0, 28
	st8 r6, r4[r0]
	ldc r0, 32
	st8 r6, r4[r0]
	ldaw r0, r4[9]
	mov r1, r6
	bl __misaligned_store
	stw r6, r4[11]
	stw r6, r4[10]
	st8 r6, r4[r8]
	ldc r0, 50
	add r0, r4, r0
	st16 r6, r0[r6]
	ldc r0, 52
	add r0, r4, r0
	ldc r1, 6
	st8 r6, r10[r1]
	ldaw r1, r4[5]
	st16 r6, r1[r6]
	stw r6, r4[4]
	ldc r8, 2
	stw r8, r0[0]
	add r0, r4, r9
	stw r6, r0[0]
	ldc r9, 60
	add r0, r4, r9
	stw r6, r0[0]
	ldc r0, 64
	add r0, r4, r0
	ldw r1, cp[.LCPI0_1]
	stw r1, r0[0]
	ldc r0, 68
	add r0, r4, r0
	stw r6, r0[0]
	ldc r0, 72
	st8 r6, r4[r0]
	ldc r0, 74
	add r0, r4, r0
	ldc r1, 228
	add r1, r4, r1
	stw r6, r1[0]
	ldc r2, 151
	mov r1, r6
	bl memset
	ldc r0, 232
	add r0, r4, r0
	ldc r1, 81
	ld8u r1, r5[r1]
	ldc r2, 82
	ld8u r2, r5[r2]
	ldc r3, 83
	ld8u r3, r5[r3]
	ldc r11, 80
	ld8u r11, r5[r11]
	shl r11, r11, 24
	shl r1, r1, 16
	or r1, r1, r11
	shl r2, r2, 8
	or r1, r1, r2
	or r1, r1, r3
	byterev r1, r1
	bl __misaligned_store
	ldc r0, 236
	add r0, r4, r0
	ldc r1, 66
	add r1, r5, r1
	ld16s r1, r1[r6]
	st16 r1, r0[r6]
	ldc r0, 240
	add r0, r4, r0
	add r1, r5, r9
	ldw r1, r1[0]
	stw r1, r0[0]
	ldc r0, 70
	ld8u r0, r5[r0]
	ldw r1, r7[0]
	ldc r2, 12
	st8 r0, r4[r2]
	stw r1, r4[4]
	ldc r0, 71
	ld8u r0, r5[r0]
	and r0, r0, r8
	bf r0, .LBB0_5
	ldc r0, 26
	add r0, r4, r0
	ldc r1, 77
	ld8u r1, r5[r1]
	ldc r2, 78
	ld8u r2, r5[r2]
	ldc r3, 79
	ld8u r3, r5[r3]
	ldc r11, 76
	ld8u r11, r5[r11]
	shl r11, r11, 24
	shl r1, r1, 16
	or r1, r1, r11
	shl r2, r2, 8
	or r1, r1, r2
	or r1, r1, r3
	byterev r1, r1
	ldc r2, 22
	add r2, r4, r2
	st16 r1, r2[r6]
	shr r1, r1, 16
	add r2, r2, 2
	st16 r1, r2[r6]
	mkmsk r1, 1
	st8 r1, r0[r6]
.LBB0_5:
	ldw r10, sp[1]
	ldw r9, sp[2]
	ldw r8, sp[3]
	ldw r7, sp[4]
	ldw r6, sp[5]
	ldw r5, sp[6]
	ldw r4, sp[7]
	retsp 8
	.cc_bottom aes67_core_receiver_init.function
.Lfunc_end0:
	.size	aes67_core_receiver_init, .Lfunc_end0-aes67_core_receiver_init

	.globl	aes67_core_receive
	.p2align	2
	.type	aes67_core_receive,@function
	.cc_top aes67_core_receive.function,aes67_core_receive
	.p2align 2
aes67_core_receive:
	ENTSP_lu6 32
	stw r4, sp[31]
	stw r5, sp[30]
	stw r6, sp[29]
	stw r7, sp[28]
	stw r8, sp[27]
	stw r9, sp[26]
	mov r7, r3
	mov r6, r1
	mov r4, r0
	stw r6, sp[13]
	stw r2, sp[14]
	ldaw r8, sp[15]
	ldaw r1, sp[13]
	mov r0, r8
	bl _ZN4padl3rtp15parse_udp_frameENSt3__14spanIKhLj4294967295EEE
	ldc r0, 40
	ld8u r0, r8[r0]
	ldc r5, 0
	eq r0, r0, 1
	bf r0, .LBB1_17
	ldc r0, 232
	add r0, r4, r0
	ldw r1, sp[21]
	shl r1, r1, 24
	ldw r2, sp[20]
	shr r2, r2, 8
	or r9, r2, r1
	bl __misaligned_load
	eq r0, r9, r0
	bf r0, .LBB1_17
	ldaw r0, sp[22]
	ld16s r0, r0[r5]
	zext r0, 16
	ldc r1, 236
	add r1, r4, r1
	ld16s r1, r1[r5]
	zext r1, 16
	eq r0, r0, r1
	bf r0, .LBB1_17
	ldw r0, sp[23]
	ldw r1, sp[24]
	stw r1, sp[6]
	stw r0, sp[5]
	ldaw r5, sp[7]
	ldaw r1, sp[5]
	mov r0, r5
	bl _ZN4padl3rtp9parse_rtpENSt3__14spanIKhLj4294967295EEE
	ldc r0, 20
	ld8u r0, r5[r0]
	bf r0, .LBB1_4
	ldw r0, sp[33]
	ldc r1, 17
	add r3, r8, r1
	stw r7, sp[2]
	stw r0, sp[1]
	ldaw r7, sp[3]
	ldaw r2, sp[7]
	mov r0, r7
	mov r1, r4
	bl _ZN4padl5aes6712Depacketizer5admitERKNS_3rtp9RtpPacketERKN9statusbar2ip11IPv4AddressEy
	ldc r0, 4
	ld8u r0, r7[r0]
	bf r0, .LBB1_6
	ldw r0, sp[34]
	ldw r1, sp[8]
	byterev r1, r1
	ldc r2, 240
	add r2, r4, r2
	ldw r2, r2[0]
	sub r1, r1, r2
	stw r1, r0[0]
	ldw r1, sp[3]
	stw r1, r0[1]
	ldw r2, sp[10]
	sub r2, r2, r6
	stw r2, r0[2]
	ldc r0, 104
	add r0, r4, r0
	ldw r2, r0[1]
	ldw r3, r0[0]
	ldc r11, 0
	mkmsk r5, 1
	ladd r6, r3, r3, r5, r11
	add r2, r2, r6
	stw r3, r0[0]
	stw r2, r0[1]
	ldc r0, 112
	add r0, r4, r0
	ldw r2, r0[1]
	ldw r3, r0[0]
	ladd r3, r1, r3, r1, r11
	add r2, r2, r3
	stw r1, r0[0]
	stw r2, r0[1]
	bu .LBB1_17
.LBB1_4:
	ldc r0, 136
	add r0, r4, r0
	ldw r1, r0[1]
	ldw r2, r0[0]
	ldc r5, 0
	mkmsk r3, 1
	ladd r11, r2, r2, r3, r5
	add r1, r1, r11
	stw r2, r0[0]
	stw r1, r0[1]
	ldc r0, 152
	add r0, r4, r0
	ldw r1, r0[1]
	ldw r2, r0[0]
	ladd r3, r2, r2, r3, r5
	add r1, r1, r3
	stw r2, r0[0]
	stw r1, r0[1]
	bu .LBB1_17
.LBB1_6:
	ldc r5, 0
	ld8u r2, r7[r5]
	ldc r0, 5
	lsu r1, r0, r2
	ldc r0, 136
	add r3, r4, r0
	ldw r11, r3[1]
	ldw r6, r3[0]
	mkmsk r0, 1
	ladd r7, r6, r6, r0, r5
	add r11, r11, r7
	stw r6, r3[0]
	stw r11, r3[1]
	bt r1, .LBB1_13
	ldc r1, 152
	add r1, r4, r1
	bru r2
	.jmptable .LBB1_15,.LBB1_8,.LBB1_9,.LBB1_10,.LBB1_11,.LBB1_12
.LBB1_8:
	ldc r1, 160
	bu .LBB1_14
.LBB1_11:
	ldc r1, 184
	bu .LBB1_14
.LBB1_9:
	ldc r1, 168
	bu .LBB1_14
.LBB1_10:
	ldc r1, 176
	bu .LBB1_14
.LBB1_12:
	ldc r1, 192
	bu .LBB1_14
.LBB1_13:
	ldc r1, 200
.LBB1_14:
	add r1, r4, r1
.LBB1_15:
	ldw r2, r1[1]
	ldw r3, r1[0]
	ladd r3, r0, r3, r0, r5
	add r2, r2, r3
	stw r0, r1[0]
	stw r2, r1[1]
.LBB1_17:
	mov r0, r5
	ldw r9, sp[26]
	ldw r8, sp[27]
	ldw r7, sp[28]
	ldw r6, sp[29]
	ldw r5, sp[30]
	ldw r4, sp[31]
	retsp 32
	.cc_bottom aes67_core_receive.function
.Lfunc_end1:
	.size	aes67_core_receive, .Lfunc_end1-aes67_core_receive

	.globl	aes67_core_receiver_counters
	.p2align	2
	.type	aes67_core_receiver_counters,@function
	.cc_top aes67_core_receiver_counters.function,aes67_core_receiver_counters
	.p2align 2
aes67_core_receiver_counters:
	ENTSP_lu6 0
	ldc r2, 104
	add r2, r0, r2
	ldw r2, r2[0]
	stw r2, r1[0]
	ldc r2, 120
	add r2, r0, r2
	ldw r2, r2[0]
	stw r2, r1[1]
	ldc r2, 136
	add r2, r0, r2
	ldw r2, r2[0]
	stw r2, r1[2]
	ldc r2, 32
	ld8u r2, r0[r2]
	bt r2, .LBB2_1
	ldc r0, 0
	stw r0, r1[3]
	retsp 0
.LBB2_1:
	ldw r0, r0[7]
	stw r0, r1[3]
	retsp 0
	.cc_bottom aes67_core_receiver_counters.function
.Lfunc_end2:
	.size	aes67_core_receiver_counters, .Lfunc_end2-aes67_core_receiver_counters

	.globl	aes67_core_sender_init
	.p2align	2
	.type	aes67_core_sender_init,@function
	.cc_top aes67_core_sender_init.function,aes67_core_sender_init
	.p2align 2
aes67_core_sender_init:
	ENTSP_lu6 40
	stw r4, sp[38]
	stw r5, sp[37]
	stw r6, sp[36]
	stw r7, sp[35]
	stw r8, sp[34]
	stw r9, sp[33]
	stw r10, sp[32]
	mov r6, r1
	stw r0, sp[1]
	ldw r0, sp[41]
	stw r0, sp[3]
	ldc r0, 81
	ld8u r10, r6[r0]
	ldc r0, 82
	ld8u r0, r6[r0]
	ldc r1, 83
	ld8u r9, r6[r1]
	ldc r1, 80
	ld8u r1, r6[r1]
	shl r1, r1, 24
	shl r11, r10, 16
	or r1, r11, r1
	shl r11, r0, 8
	or r1, r1, r11
	or r1, r1, r9
	byterev r1, r1
	stw r1, sp[2]
	zext r10, 7
	ldc r5, 0
	ldaw r7, sp[24]
	mkmsk r1, 1
	st16 r1, r7[r5]
	ldc r1, 2
	or r11, r7, r1
	ldc r4, 94
	st8 r4, r11[r5]
	mkmsk r8, 2
	or r4, r7, r8
	st8 r10, r4[r5]
	ldc r4, 4
	st8 r0, r7[r4]
	ldc r11, 5
	st8 r9, r7[r11]
	ld8u r9, r2[r5]
	mkmsk r0, 1
	ld8u r10, r2[r0]
	ld8u r0, r2[r1]
	ld8u r1, r2[r8]
	ld8u r4, r2[r4]
	ld8u r2, r2[r11]
	ldc r11, 6
	st8 r9, r7[r11]
	mkmsk r11, 3
	st8 r10, r7[r11]
	mkmsk r10, 1
	ldc r11, 8
	st8 r0, r7[r11]
	ldc r0, 9
	st8 r1, r7[r0]
	ldc r0, 10
	st8 r4, r7[r0]
	ldc r0, 11
	st8 r2, r7[r0]
	ldc r0, 12
	st8 r5, r7[r0]
	ldc r0, 16
	st8 r5, r7[r0]
	ldc r0, 17
	add r0, r7, r0
	ld8u r1, r3[r10]
	ldc r2, 2
	ld8u r2, r3[r2]
	ld8u r11, r3[r8]
	ld8u r3, r3[r5]
	shl r3, r3, 24
	shl r1, r1, 16
	or r1, r1, r3
	shl r2, r2, 8
	or r1, r1, r2
	or r1, r1, r11
	byterev r1, r1
	bl __misaligned_store
	ldc r0, 21
	add r9, r7, r0
	mov r0, r9
	ldw r1, sp[2]
	bl __misaligned_store
	ldc r0, 26
	add r0, r7, r0
	ldc r1, 66
	add r1, r6, r1
	ld16s r1, r1[r5]
	st16 r1, r0[r5]
	ldaw r0, sp[31]
	st16 r1, r0[r5]
	ldc r0, 84
	ld8u r0, r6[r0]
	ldc r1, 30
	st8 r0, r7[r1]
	mkmsk r0, 5
	ldw r1, sp[3]
	st8 r1, r7[r0]
	ldc r0, 56
	add r0, r6, r0
	ldw r0, r0[0]
	ldc r1, 64
	add r1, r6, r1
	ld16s r1, r1[r5]
	zext r1, 16
	mul r0, r0, r1
	ldc r1, 69
	ld8u r1, r6[r1]
	mul r8, r0, r1
	ldc r0, 70
	ld8u r2, r6[r0]
	ldaw r6, sp[4]
	mov r0, r6
	mov r1, r7
	mov r3, r8
	bl _ZN4padl3rtp21frame_header_templateERKNS0_15FrameAddressingEhj
	bf r8, .LBB3_4
	ldc r0, 76
	ld8u r0, r6[r0]
	zext r0, 1
	bf r0, .LBB3_4
	mov r0, r9
	bl __misaligned_load
	ldc r1, 240
	and r0, r0, r1
	ldc r1, 224
	eq r0, r0, r1
	bf r0, .LBB3_4
	ldaw r1, sp[4]
	ldc r5, 58
	ldw r4, sp[1]
	mov r0, r4
	mov r2, r5
	bl memcpy
	ldw r0, sp[19]
	st8 r0, r4[r5]
	mov r5, r10
.LBB3_4:
	mov r0, r5
	ldw r10, sp[32]
	ldw r9, sp[33]
	ldw r8, sp[34]
	ldw r7, sp[35]
	ldw r6, sp[36]
	ldw r5, sp[37]
	ldw r4, sp[38]
	retsp 40
	.cc_bottom aes67_core_sender_init.function
.Lfunc_end3:
	.size	aes67_core_sender_init, .Lfunc_end3-aes67_core_sender_init

	.globl	aes67_core_receiver_init.nstackwords
	.weak	aes67_core_receiver_init.nstackwords
	.set	aes67_core_receiver_init.nstackwords,((__misaligned_store.nstackwords $M memset.nstackwords) + 8)
	.globl	aes67_core_receiver_init.maxcores
	.weak	aes67_core_receiver_init.maxcores
	.set	aes67_core_receiver_init.maxcores,__misaligned_store.maxcores $M memset.maxcores $M 1
	.globl	aes67_core_receiver_init.maxtimers
	.weak	aes67_core_receiver_init.maxtimers
	.set	aes67_core_receiver_init.maxtimers,__misaligned_store.maxtimers $M memset.maxtimers $M 0
	.globl	aes67_core_receiver_init.maxchanends
	.weak	aes67_core_receiver_init.maxchanends
	.set	aes67_core_receiver_init.maxchanends,__misaligned_store.maxchanends $M memset.maxchanends $M 0
	.globl	aes67_core_receive.nstackwords
	.weak	aes67_core_receive.nstackwords
	.set	aes67_core_receive.nstackwords,((_ZN4padl3rtp15parse_udp_frameENSt3__14spanIKhLj4294967295EEE.nstackwords $M _ZN4padl3rtp9parse_rtpENSt3__14spanIKhLj4294967295EEE.nstackwords $M _ZN4padl5aes6712Depacketizer5admitERKNS_3rtp9RtpPacketERKN9statusbar2ip11IPv4AddressEy.nstackwords $M __misaligned_load.nstackwords) + 32)
	.globl	aes67_core_receive.maxcores
	.weak	aes67_core_receive.maxcores
	.set	aes67_core_receive.maxcores,_ZN4padl3rtp15parse_udp_frameENSt3__14spanIKhLj4294967295EEE.maxcores $M _ZN4padl3rtp9parse_rtpENSt3__14spanIKhLj4294967295EEE.maxcores $M _ZN4padl5aes6712Depacketizer5admitERKNS_3rtp9RtpPacketERKN9statusbar2ip11IPv4AddressEy.maxcores $M __misaligned_load.maxcores $M 1
	.globl	aes67_core_receive.maxtimers
	.weak	aes67_core_receive.maxtimers
	.set	aes67_core_receive.maxtimers,_ZN4padl3rtp15parse_udp_frameENSt3__14spanIKhLj4294967295EEE.maxtimers $M _ZN4padl3rtp9parse_rtpENSt3__14spanIKhLj4294967295EEE.maxtimers $M _ZN4padl5aes6712Depacketizer5admitERKNS_3rtp9RtpPacketERKN9statusbar2ip11IPv4AddressEy.maxtimers $M __misaligned_load.maxtimers $M 0
	.globl	aes67_core_receive.maxchanends
	.weak	aes67_core_receive.maxchanends
	.set	aes67_core_receive.maxchanends,_ZN4padl3rtp15parse_udp_frameENSt3__14spanIKhLj4294967295EEE.maxchanends $M _ZN4padl3rtp9parse_rtpENSt3__14spanIKhLj4294967295EEE.maxchanends $M _ZN4padl5aes6712Depacketizer5admitERKNS_3rtp9RtpPacketERKN9statusbar2ip11IPv4AddressEy.maxchanends $M __misaligned_load.maxchanends $M 0
	.globl	aes67_core_receiver_counters.nstackwords
	.weak	aes67_core_receiver_counters.nstackwords
	.set	aes67_core_receiver_counters.nstackwords,0
	.globl	aes67_core_receiver_counters.maxcores
	.weak	aes67_core_receiver_counters.maxcores
	.set	aes67_core_receiver_counters.maxcores,1
	.globl	aes67_core_receiver_counters.maxtimers
	.weak	aes67_core_receiver_counters.maxtimers
	.set	aes67_core_receiver_counters.maxtimers,0
	.globl	aes67_core_receiver_counters.maxchanends
	.weak	aes67_core_receiver_counters.maxchanends
	.set	aes67_core_receiver_counters.maxchanends,0
	.globl	aes67_core_sender_init.nstackwords
	.weak	aes67_core_sender_init.nstackwords
	.set	aes67_core_sender_init.nstackwords,((_ZN4padl3rtp21frame_header_templateERKNS0_15FrameAddressingEhj.nstackwords $M __misaligned_load.nstackwords $M __misaligned_store.nstackwords $M memcpy.nstackwords) + 40)
	.globl	aes67_core_sender_init.maxcores
	.weak	aes67_core_sender_init.maxcores
	.set	aes67_core_sender_init.maxcores,_ZN4padl3rtp21frame_header_templateERKNS0_15FrameAddressingEhj.maxcores $M __misaligned_load.maxcores $M __misaligned_store.maxcores $M memcpy.maxcores $M 1
	.globl	aes67_core_sender_init.maxtimers
	.weak	aes67_core_sender_init.maxtimers
	.set	aes67_core_sender_init.maxtimers,_ZN4padl3rtp21frame_header_templateERKNS0_15FrameAddressingEhj.maxtimers $M __misaligned_load.maxtimers $M __misaligned_store.maxtimers $M memcpy.maxtimers $M 0
	.globl	aes67_core_sender_init.maxchanends
	.weak	aes67_core_sender_init.maxchanends
	.set	aes67_core_sender_init.maxchanends,_ZN4padl3rtp21frame_header_templateERKNS0_15FrameAddressingEhj.maxchanends $M __misaligned_load.maxchanends $M __misaligned_store.maxchanends $M memcpy.maxchanends $M 0
