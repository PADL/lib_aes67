	.issue_mode single
	.file	"ptp_estimator.cpp"
	.text
	.globl	_ZN4padl3ptp18AveragingEstimator13change_masterEv
	.p2align	1
	.type	_ZN4padl3ptp18AveragingEstimator13change_masterEv,@function
	.cc_top _ZN4padl3ptp18AveragingEstimator13change_masterEv.function,_ZN4padl3ptp18AveragingEstimator13change_masterEv
	.p2align 2
_ZN4padl3ptp18AveragingEstimator13change_masterEv:
	ENTSP_lu6 0
	ldc r2, 32
	ldc r1, 0
	st8 r1, r0[r2]
	ldc r2, 64
	add r2, r0, r2
	stw r1, r2[0]
	ldc r2, 34
	ld8u r2, r0[r2]
	bt r2, .LBB0_2
	ldw r2, r0[5]
	stw r2, r0[4]
	ldc r2, 33
	st8 r1, r0[r2]
	ldaw r2, r0[9]
	stw r1, r0[9]
	stw r1, r0[10]
	stw r1, r0[11]
	stw r1, r2[3]
.LBB0_2:
	ldc r2, 112
	ld8u r3, r0[r2]
	eq r3, r3, 1
	bf r3, .LBB0_4
	add r0, r0, r2
	st8 r1, r0[r1]
.LBB0_4:
	retsp 0
	.cc_bottom _ZN4padl3ptp18AveragingEstimator13change_masterEv.function
.Lfunc_end0:
	.size	_ZN4padl3ptp18AveragingEstimator13change_masterEv, .Lfunc_end0-_ZN4padl3ptp18AveragingEstimator13change_masterEv

	.globl	_ZN4padl3ptp18AveragingEstimator11forget_rateEv
	.p2align	1
	.type	_ZN4padl3ptp18AveragingEstimator11forget_rateEv,@function
	.cc_top _ZN4padl3ptp18AveragingEstimator11forget_rateEv.function,_ZN4padl3ptp18AveragingEstimator11forget_rateEv
	.p2align 2
_ZN4padl3ptp18AveragingEstimator11forget_rateEv:
	ENTSP_lu6 0
	ldc r1, 33
	ldc r2, 0
	st8 r2, r0[r1]
	ldaw r1, r0[9]
	stw r2, r0[9]
	stw r2, r0[10]
	stw r2, r0[11]
	stw r2, r1[3]
	retsp 0
	.cc_bottom _ZN4padl3ptp18AveragingEstimator11forget_rateEv.function
.Lfunc_end1:
	.size	_ZN4padl3ptp18AveragingEstimator11forget_rateEv, .Lfunc_end1-_ZN4padl3ptp18AveragingEstimator11forget_rateEv

	.globl	_ZN4padl3ptp18AveragingEstimator9lose_lockEv
	.p2align	1
	.type	_ZN4padl3ptp18AveragingEstimator9lose_lockEv,@function
	.cc_top _ZN4padl3ptp18AveragingEstimator9lose_lockEv.function,_ZN4padl3ptp18AveragingEstimator9lose_lockEv
	.p2align 2
_ZN4padl3ptp18AveragingEstimator9lose_lockEv:
	ENTSP_lu6 2
	ldc r2, 34
	ld8u r1, r0[r2]
	bt r1, .LBB2_1
	ldaw r1, r0[5]
	bu .LBB2_3
.LBB2_1:
	ldaw r1, r0[4]
.LBB2_3:
	ldw r1, r1[0]
	stw r1, r0[5]
	ldc r1, 0
	st8 r1, r0[r2]
	ldaw r2, r0[8]
	st16 r1, r2[r1]
	ldaw r0, r0[9]
	ldc r2, 20
	bl memset
	retsp 2
	.cc_bottom _ZN4padl3ptp18AveragingEstimator9lose_lockEv.function
.Lfunc_end2:
	.size	_ZN4padl3ptp18AveragingEstimator9lose_lockEv, .Lfunc_end2-_ZN4padl3ptp18AveragingEstimator9lose_lockEv

	.section	.cp.rodata.cst4,"aMc",@progbits,4
	.p2align	2
.LCPI3_0:
	.long	1000000
	.text
	.globl	_ZN4padl3ptp18AveragingEstimator8is_strayEv
	.p2align	1
	.type	_ZN4padl3ptp18AveragingEstimator8is_strayEv,@function
	.cc_top _ZN4padl3ptp18AveragingEstimator8is_strayEv.function,_ZN4padl3ptp18AveragingEstimator8is_strayEv
	.p2align 2
_ZN4padl3ptp18AveragingEstimator8is_strayEv:
	ENTSP_lu6 4
	stw r4, sp[2]
	stw r5, sp[1]
	ldw r1, r0[7]
	ldw r3, r0[6]
	ldc r4, 0
	lsub r5, r2, r4, r3, r4
	ashr r11, r1, 32
	bt r11, .LBB3_1
	bf r11, .LBB3_3
.LBB3_4:
	bt r1, .LBB3_5
.LBB3_6:
	ldw r1, cp[.LCPI3_0]
	lsu r1, r1, r2
	bu .LBB3_7
.LBB3_1:
	lsub r5, r1, r4, r1, r5
	bt r11, .LBB3_4
.LBB3_3:
	mov r2, r3
	bf r1, .LBB3_6
.LBB3_5:
	eq r1, r1, 0
	eq r1, r1, 0
.LBB3_7:
	ldc r2, 52
	add r2, r0, r2
	bt r1, .LBB3_8
	mov r1, r4
	bu .LBB3_10
.LBB3_8:
	ldw r1, r2[0]
	add r1, r1, 1
.LBB3_10:
	stw r1, r2[0]
	bf r1, .LBB3_18
	ldc r2, 112
	ld8u r3, r0[r2]
	eq r3, r3, 1
	bf r3, .LBB3_13
	add r2, r0, r2
	ldc r3, 0
	st8 r3, r2[r3]
.LBB3_13:
	ldc r2, 34
	ld8u r2, r0[r2]
	eq r2, r2, 1
	bf r2, .LBB3_17
	ldc r2, 2
	lss r1, r2, r1
	bt r1, .LBB3_17
	ldc r1, 32
	ld8u r1, r0[r1]
	zext r1, 1
	bf r1, .LBB3_17
	mkmsk r4, 1
	bu .LBB3_18
.LBB3_17:
	bl _ZN4padl3ptp18AveragingEstimator9lose_lockEv
.LBB3_18:
	mov r0, r4
	ldw r5, sp[1]
	ldw r4, sp[2]
	retsp 4
	.cc_bottom _ZN4padl3ptp18AveragingEstimator8is_strayEv.function
.Lfunc_end3:
	.size	_ZN4padl3ptp18AveragingEstimator8is_strayEv, .Lfunc_end3-_ZN4padl3ptp18AveragingEstimator8is_strayEv

	.globl	_ZN4padl3ptp18AveragingEstimator7on_syncExx
	.p2align	1
	.type	_ZN4padl3ptp18AveragingEstimator7on_syncExx,@function
	.cc_top _ZN4padl3ptp18AveragingEstimator7on_syncExx.function,_ZN4padl3ptp18AveragingEstimator7on_syncExx
	.p2align 2
_ZN4padl3ptp18AveragingEstimator7on_syncExx:
	ENTSP_lu6 12
	stw r4, sp[10]
	stw r5, sp[9]
	stw r6, sp[8]
	stw r7, sp[7]
	stw r8, sp[6]
	stw r9, sp[5]
	stw r10, sp[4]
	mov r7, r3
	mov r4, r0
	ldw r8, sp[13]
	ldc r0, 56
	add r10, r4, r0
	ldw r0, r10[1]
	ldw r3, r10[0]
	ldc r6, 0
	stw r1, sp[2]
	ladd r1, r9, r3, r1, r6
	stw r2, sp[3]
	ladd r0, r5, r0, r2, r1
	mov r0, r4
	mov r1, r7
	mov r2, r8
	bl _ZNK4padl3ptp7TimeMap2atEx
	lsub r2, r0, r9, r0, r6
	lsub r2, r1, r5, r1, r2
	stw r0, r4[6]
	stw r1, r4[7]
	mov r0, r4
	bl _ZN4padl3ptp18AveragingEstimator8is_strayEv
	mov r9, r0
	bt r9, .LBB4_2
	stw r8, sp[1]
	mov r0, r4
	ldw r6, sp[2]
	mov r1, r6
	ldw r5, sp[3]
	mov r2, r5
	mov r3, r7
	bl _ZN4padl3ptp18AveragingEstimator11update_rateExx
	mov r0, r4
	bl _ZN4padl3ptp18AveragingEstimator12update_delayEv
	stw r8, r4[1]
	stw r7, r4[0]
	ldw r0, r10[1]
	ldw r1, r10[0]
	ldc r2, 0
	ladd r2, r1, r1, r6, r2
	ladd r2, r0, r0, r5, r2
	stw r1, r4[2]
	stw r0, r4[3]
.LBB4_2:
	mkmsk r0, 1
	xor r0, r9, r0
	ldw r10, sp[4]
	ldw r9, sp[5]
	ldw r8, sp[6]
	ldw r7, sp[7]
	ldw r6, sp[8]
	ldw r5, sp[9]
	ldw r4, sp[10]
	retsp 12
	.cc_bottom _ZN4padl3ptp18AveragingEstimator7on_syncExx.function
.Lfunc_end4:
	.size	_ZN4padl3ptp18AveragingEstimator7on_syncExx, .Lfunc_end4-_ZN4padl3ptp18AveragingEstimator7on_syncExx

	.weak	_ZNK4padl3ptp7TimeMap2atEx
	.p2align	1
	.type	_ZNK4padl3ptp7TimeMap2atEx,@function
	.cc_top _ZNK4padl3ptp7TimeMap2atEx.function,_ZNK4padl3ptp7TimeMap2atEx
	.p2align 2
_ZNK4padl3ptp7TimeMap2atEx:
	ENTSP_lu6 4
	stw r4, sp[3]
	stw r5, sp[2]
	stw r6, sp[1]
	ldw r3, r0[1]
	ldw r11, r0[0]
	ldc r4, 0
	lsub r11, r1, r1, r11, r4
	lsub r3, r2, r2, r3, r11
	ldw r3, r0[3]
	ldw r11, r0[2]
	ladd r11, r5, r11, r1, r4
	ladd r3, r6, r3, r2, r11
	bl _ZNK4padl3ptp7TimeMap6gainedEx
	ladd r2, r0, r5, r0, r4
	ladd r2, r1, r6, r1, r2
	ldw r6, sp[1]
	ldw r5, sp[2]
	ldw r4, sp[3]
	retsp 4
	.cc_bottom _ZNK4padl3ptp7TimeMap2atEx.function
.Lfunc_end5:
	.size	_ZNK4padl3ptp7TimeMap2atEx, .Lfunc_end5-_ZNK4padl3ptp7TimeMap2atEx

	.section	.cp.rodata.cst4,"aMc",@progbits,4
	.p2align	2
.LCPI6_0:
	.long	3115098112
	.text
	.globl	_ZN4padl3ptp18AveragingEstimator11update_rateExx
	.p2align	1
	.type	_ZN4padl3ptp18AveragingEstimator11update_rateExx,@function
	.cc_top _ZN4padl3ptp18AveragingEstimator11update_rateExx.function,_ZN4padl3ptp18AveragingEstimator11update_rateExx
	.p2align 2
_ZN4padl3ptp18AveragingEstimator11update_rateExx:
	ENTSP_lu6 10
	stw r4, sp[8]
	stw r5, sp[7]
	stw r6, sp[6]
	stw r7, sp[5]
	stw r8, sp[4]
	stw r9, sp[3]
	stw r10, sp[2]
	mov r11, r2
	mov r4, r1
	ldw r2, sp[11]
	ldw r6, r0[1]
	ldw r1, r0[0]
	ldc r5, 0
	lsub r3, r1, r3, r1, r5
	lsub r3, r2, r2, r6, r3
	ldc r3, 56
	add r3, r0, r3
	ldw r6, r3[1]
	ldw r3, r3[0]
	ladd r4, r3, r3, r4, r5
	ladd r4, r11, r6, r11, r4
	ldw r4, r0[3]
	ldw r6, r0[2]
	lsub r6, r3, r3, r6, r5
	lsub r4, r11, r11, r4, r6
	ldc r6, 32
	ld8u r4, r0[r6]
	mkmsk r7, 1
	st8 r7, r0[r6]
	lss r8, r11, r2
	eq r6, r11, r2
	lsu r7, r3, r1
	mov r10, r7
	bt r6, .LBB6_2
	mov r10, r8
.LBB6_2:
	mov r6, r11
	bt r10, .LBB6_4
	mov r6, r2
.LBB6_4:
	mov r9, r3
	bt r10, .LBB6_6
	mov r9, r1
.LBB6_6:
	eq r10, r2, r11
	bt r10, .LBB6_8
	mov r7, r8
.LBB6_8:
	mov r8, r2
	bt r7, .LBB6_10
	mov r8, r11
.LBB6_10:
	mov r10, r1
	bt r7, .LBB6_12
	mov r10, r3
.LBB6_12:
	eq r4, r4, 1
	bf r4, .LBB6_22
	bt r6, .LBB6_14
	eq r4, r9, 0
	bf r4, .LBB6_17
	bu .LBB6_22
.LBB6_14:
	lss r4, r6, r5
	bt r4, .LBB6_22
.LBB6_17:
	eq r4, r8, 3
	bt r4, .LBB6_18
	mkmsk r4, 2
	lss r4, r4, r8
	bf r4, .LBB6_21
	bu .LBB6_22
.LBB6_18:
	ldw r4, cp[.LCPI6_0]
	lsu r4, r4, r10
	bt r4, .LBB6_22
.LBB6_21:
	lsub r4, r3, r3, r1, r5
	lsub r4, r11, r11, r2, r4
	stw r11, sp[1]
	bl _ZN4padl3ptp18AveragingEstimator7compareExx
.LBB6_22:
	ldw r10, sp[2]
	ldw r9, sp[3]
	ldw r8, sp[4]
	ldw r7, sp[5]
	ldw r6, sp[6]
	ldw r5, sp[7]
	ldw r4, sp[8]
	retsp 10
	.cc_bottom _ZN4padl3ptp18AveragingEstimator11update_rateExx.function
.Lfunc_end6:
	.size	_ZN4padl3ptp18AveragingEstimator11update_rateExx, .Lfunc_end6-_ZN4padl3ptp18AveragingEstimator11update_rateExx

	.globl	_ZN4padl3ptp18AveragingEstimator12update_delayEv
	.p2align	1
	.type	_ZN4padl3ptp18AveragingEstimator12update_delayEv,@function
	.cc_top _ZN4padl3ptp18AveragingEstimator12update_delayEv.function,_ZN4padl3ptp18AveragingEstimator12update_delayEv
	.p2align 2
_ZN4padl3ptp18AveragingEstimator12update_delayEv:
	ENTSP_lu6 6
	stw r4, sp[4]
	stw r5, sp[3]
	stw r6, sp[2]
	stw r7, sp[1]
	mov r4, r0
	ldc r0, 112
	ld8u r1, r4[r0]
	zext r1, 1
	bf r1, .LBB7_4
	add r0, r4, r0
	ldc r1, 104
	add r1, r4, r1
	ldw r2, r1[1]
	ldw r1, r1[0]
	ldc r5, 0
	st8 r5, r0[r5]
	mov r0, r4
	bl _ZN4padl3ptp18AveragingEstimator12median_delayEx
	ldc r2, 64
	add r2, r4, r2
	ldw r2, r2[0]
	ldc r3, 10
	lsu r3, r2, r3
	ldc r2, 56
	bt r3, .LBB7_3
	add r3, r4, r2
	ldw r11, r3[1]
	ldw r3, r3[0]
	lsub r6, r0, r0, r3, r5
	lsub r6, r1, r1, r11, r6
	ashr r6, r1, 32
	ldc r7, 27
	shr r6, r6, r7
	ladd r6, r0, r0, r6, r5
	add r1, r1, r6
	ashr r6, r1, 5
	shl r1, r1, r7
	shr r0, r0, 5
	or r0, r0, r1
	ladd r1, r0, r0, r3, r5
	ladd r3, r1, r6, r11, r1
.LBB7_3:
	add r2, r4, r2
	stw r1, r2[1]
	stw r0, r2[0]
.LBB7_4:
	ldw r7, sp[1]
	ldw r6, sp[2]
	ldw r5, sp[3]
	ldw r4, sp[4]
	retsp 6
	.cc_bottom _ZN4padl3ptp18AveragingEstimator12update_delayEv.function
.Lfunc_end7:
	.size	_ZN4padl3ptp18AveragingEstimator12update_delayEv, .Lfunc_end7-_ZN4padl3ptp18AveragingEstimator12update_delayEv

	.globl	_ZN4padl3ptp18AveragingEstimator8move_mapExx
	.p2align	1
	.type	_ZN4padl3ptp18AveragingEstimator8move_mapExx,@function
	.cc_top _ZN4padl3ptp18AveragingEstimator8move_mapExx.function,_ZN4padl3ptp18AveragingEstimator8move_mapExx
	.p2align 2
_ZN4padl3ptp18AveragingEstimator8move_mapExx:
	ENTSP_lu6 0
	extsp 2
	stw r4, sp[0]
	ldw r11, sp[3]
	stw r11, r0[1]
	stw r3, r0[0]
	ldc r3, 56
	add r3, r0, r3
	ldw r11, r3[1]
	ldw r3, r3[0]
	ldc r4, 0
	ladd r3, r1, r3, r1, r4
	ladd r3, r2, r11, r2, r3
	stw r1, r0[2]
	stw r2, r0[3]
	ldw r4, sp[0]
	ldaw sp, sp[2]
	retsp 0
	.cc_bottom _ZN4padl3ptp18AveragingEstimator8move_mapExx.function
.Lfunc_end8:
	.size	_ZN4padl3ptp18AveragingEstimator8move_mapExx, .Lfunc_end8-_ZN4padl3ptp18AveragingEstimator8move_mapExx

	.globl	_ZN4padl3ptp18AveragingEstimator7compareExx
	.p2align	1
	.type	_ZN4padl3ptp18AveragingEstimator7compareExx,@function
	.cc_top _ZN4padl3ptp18AveragingEstimator7compareExx.function,_ZN4padl3ptp18AveragingEstimator7compareExx
	.p2align 2
_ZN4padl3ptp18AveragingEstimator7compareExx:
	ENTSP_lu6 8
	stw r4, sp[6]
	stw r5, sp[5]
	stw r6, sp[4]
	stw r7, sp[3]
	stw r8, sp[2]
	stw r9, sp[1]
	mov r4, r2
	mov r5, r1
	mov r6, r0
	ldw r1, sp[9]
	ldc r0, 9
	ldc r11, 0
	lsub r8, r2, r11, r3, r11
	ashr r9, r1, 32
	bt r9, .LBB9_2
	mov r2, r3
.LBB9_2:
	ashr r7, r4, r0
	bf r9, .LBB9_4
	lsub r11, r1, r11, r1, r8
.LBB9_4:
	eq r11, r1, r7
	bt r11, .LBB9_5
	lss r0, r7, r1
	bu .LBB9_7
.LBB9_5:
	ldc r1, 23
	shl r1, r4, r1
	shr r0, r5, r0
	or r0, r0, r1
	lsu r0, r0, r2
.LBB9_7:
	eq r0, r0, 0
	bt r0, .LBB9_9
	mov r0, r6
	bl _ZN4padl3ptp18AveragingEstimator14count_unstableEv
	bu .LBB9_10
.LBB9_9:
	shl r1, r3, 4
	ldc r0, 0
	mov r2, r5
	mov r3, r4
	bl __divdi3
	mov r1, r0
	mov r0, r6
	mov r2, r5
	mov r3, r4
	bl _ZN4padl3ptp18AveragingEstimator12average_rateElx
.LBB9_10:
	ldw r9, sp[1]
	ldw r8, sp[2]
	ldw r7, sp[3]
	ldw r6, sp[4]
	ldw r5, sp[5]
	ldw r4, sp[6]
	retsp 8
	.cc_bottom _ZN4padl3ptp18AveragingEstimator7compareExx.function
.Lfunc_end9:
	.size	_ZN4padl3ptp18AveragingEstimator7compareExx, .Lfunc_end9-_ZN4padl3ptp18AveragingEstimator7compareExx

	.globl	_ZN4padl3ptp18AveragingEstimator14count_unstableEv
	.p2align	1
	.type	_ZN4padl3ptp18AveragingEstimator14count_unstableEv,@function
	.cc_top _ZN4padl3ptp18AveragingEstimator14count_unstableEv.function,_ZN4padl3ptp18AveragingEstimator14count_unstableEv
	.p2align 2
_ZN4padl3ptp18AveragingEstimator14count_unstableEv:
	ENTSP_lu6 2
	ldc r1, 0
	stw r1, r0[9]
	stw r1, r0[11]
	stw r1, r0[10]
	ldc r1, 48
	add r1, r0, r1
	ldw r2, r1[0]
	add r2, r2, 1
	stw r2, r1[0]
	eq r1, r2, 6
	bf r1, .LBB10_2
	bl _ZN4padl3ptp18AveragingEstimator9lose_lockEv
.LBB10_2:
	retsp 2
	.cc_bottom _ZN4padl3ptp18AveragingEstimator14count_unstableEv.function
.Lfunc_end10:
	.size	_ZN4padl3ptp18AveragingEstimator14count_unstableEv, .Lfunc_end10-_ZN4padl3ptp18AveragingEstimator14count_unstableEv

	.section	.cp.rodata.cst4,"aMc",@progbits,4
	.p2align	2
.LCPI11_0:
	.long	67108864
	.text
	.globl	_ZN4padl3ptp18AveragingEstimator12average_rateElx
	.p2align	1
	.type	_ZN4padl3ptp18AveragingEstimator12average_rateElx,@function
	.cc_top _ZN4padl3ptp18AveragingEstimator12average_rateElx.function,_ZN4padl3ptp18AveragingEstimator12average_rateElx
	.p2align 2
_ZN4padl3ptp18AveragingEstimator12average_rateElx:
	ENTSP_lu6 6
	stw r4, sp[4]
	stw r5, sp[3]
	stw r6, sp[2]
	stw r7, sp[1]
	ldc r11, 33
	ld8u r4, r0[r11]
	bf r4, .LBB11_1
	ldw r11, r0[4]
	lss r4, r11, r1
	bt r4, .LBB11_3
	sub r4, r11, r1
	bu .LBB11_5
.LBB11_1:
	add r2, r0, r11
	stw r1, r0[4]
	ldc r0, 0
	mkmsk r1, 1
	st8 r1, r2[r0]
	bu .LBB11_8
.LBB11_3:
	sub r4, r1, r11
.LBB11_5:
	ldw r5, cp[.LCPI11_0]
	lsu r4, r4, r5
	bt r4, .LBB11_7
	bl _ZN4padl3ptp18AveragingEstimator14count_unstableEv
	bu .LBB11_8
.LBB11_7:
	ashr r4, r1, 32
	ashr r5, r11, 32
	ldc r6, 0
	lsub r7, r1, r1, r11, r6
	lsub r5, r4, r4, r5, r7
	ashr r5, r4, 32
	ldc r7, 27
	shr r5, r5, r7
	ladd r5, r1, r1, r5, r6
	add r4, r4, r5
	shl r4, r4, r7
	shr r1, r1, 5
	or r1, r1, r4
	add r1, r11, r1
	stw r1, r0[4]
	mov r1, r2
	mov r2, r3
	bl _ZN4padl3ptp18AveragingEstimator12count_stableEx
.LBB11_8:
	ldw r7, sp[1]
	ldw r6, sp[2]
	ldw r5, sp[3]
	ldw r4, sp[4]
	retsp 6
	.cc_bottom _ZN4padl3ptp18AveragingEstimator12average_rateElx.function
.Lfunc_end11:
	.size	_ZN4padl3ptp18AveragingEstimator12average_rateElx, .Lfunc_end11-_ZN4padl3ptp18AveragingEstimator12average_rateElx

	.section	.cp.rodata.cst4,"aMc",@progbits,4
	.p2align	2
.LCPI12_0:
	.long	700000000
.LCPI12_1:
	.long	699999999
	.text
	.globl	_ZN4padl3ptp18AveragingEstimator12count_stableEx
	.p2align	1
	.type	_ZN4padl3ptp18AveragingEstimator12count_stableEx,@function
	.cc_top _ZN4padl3ptp18AveragingEstimator12count_stableEx.function,_ZN4padl3ptp18AveragingEstimator12count_stableEx
	.p2align 2
_ZN4padl3ptp18AveragingEstimator12count_stableEx:
	ENTSP_lu6 0
	extsp 6
	stw r4, sp[4]
	stw r5, sp[3]
	stw r6, sp[2]
	stw r7, sp[1]
	stw r8, sp[0]
	ldc r3, 48
	add r3, r0, r3
	ldc r11, 0
	stw r11, r3[0]
	ldw r4, r0[9]
	ldc r3, 5
	lss r6, r4, r3
	mov r5, r4
	bt r6, .LBB12_2
	mov r5, r3
.LBB12_2:
	add r3, r5, 1
	stw r3, r0[9]
	ldw r5, r0[11]
	ldw r6, r0[10]
	ladd r6, r1, r6, r1, r11
	ladd r5, r2, r5, r2, r6
	ldw r5, cp[.LCPI12_0]
	bt r2, .LBB12_3
	lsu r6, r1, r5
	bu .LBB12_5
.LBB12_3:
	lss r6, r2, r11
.LBB12_5:
	mov r7, r2
	bt r6, .LBB12_7
	mov r7, r11
.LBB12_7:
	mov r8, r1
	bt r6, .LBB12_9
	mov r8, r5
.LBB12_9:
	stw r8, r0[10]
	stw r7, r0[11]
	lss r4, r11, r4
	bt r2, .LBB12_10
	ldw r2, cp[.LCPI12_1]
	lsu r1, r2, r1
	bu .LBB12_12
.LBB12_10:
	lss r1, r11, r2
.LBB12_12:
	and r1, r4, r1
	ldc r2, 34
	ld8u r11, r0[r2]
	or r1, r11, r1
	eq r3, r3, 6
	or r1, r1, r3
	st8 r1, r0[r2]
	ldw r8, sp[0]
	ldw r7, sp[1]
	ldw r6, sp[2]
	ldw r5, sp[3]
	ldw r4, sp[4]
	ldaw sp, sp[6]
	retsp 0
	.cc_bottom _ZN4padl3ptp18AveragingEstimator12count_stableEx.function
.Lfunc_end12:
	.size	_ZN4padl3ptp18AveragingEstimator12count_stableEx, .Lfunc_end12-_ZN4padl3ptp18AveragingEstimator12count_stableEx

	.section	.cp.rodata.cst4,"aMc",@progbits,4
	.p2align	2
.LCPI13_0:
	.long	100000000
	.text
	.globl	_ZN4padl3ptp18AveragingEstimator8on_delayExx
	.p2align	1
	.type	_ZN4padl3ptp18AveragingEstimator8on_delayExx,@function
	.cc_top _ZN4padl3ptp18AveragingEstimator8on_delayExx.function,_ZN4padl3ptp18AveragingEstimator8on_delayExx
	.p2align 2
_ZN4padl3ptp18AveragingEstimator8on_delayExx:
	ENTSP_lu6 4
	stw r4, sp[3]
	stw r5, sp[2]
	stw r6, sp[1]
	mov r5, r2
	mov r6, r1
	mov r4, r0
	ldc r0, 32
	ld8u r0, r4[r0]
	eq r0, r0, 1
	bf r0, .LBB13_16
	ldc r0, 33
	ld8u r0, r4[r0]
	zext r0, 1
	bf r0, .LBB13_16
	ldw r2, sp[5]
	mov r0, r4
	mov r1, r3
	bl _ZNK4padl3ptp7TimeMap2atEx
	ldc r2, 0
	lsub r3, r0, r6, r0, r2
	lsub r3, r1, r5, r1, r3
	ldc r3, 56
	add r3, r4, r3
	ldw r11, r3[1]
	ldw r3, r3[0]
	ladd r3, r0, r0, r3, r2
	ladd r3, r1, r1, r11, r3
	mkmsk r3, 5
	shr r11, r1, r3
	ladd r0, r11, r0, r11, r2
	add r1, r1, r0
	ashr r0, r1, 1
	shl r1, r1, r3
	shr r3, r11, 1
	or r1, r3, r1
	lsub r5, r11, r2, r1, r2
	ashr r3, r0, 32
	bt r3, .LBB13_4
	mov r11, r1
.LBB13_4:
	bt r3, .LBB13_5
	mov r5, r0
	bf r5, .LBB13_9
.LBB13_8:
	eq r11, r5, 0
	eq r11, r11, 0
	bf r11, .LBB13_11
	bu .LBB13_16
.LBB13_5:
	lsub r6, r5, r2, r0, r5
	bt r5, .LBB13_8
.LBB13_9:
	ldw r5, cp[.LCPI13_0]
	lsu r11, r5, r11
	bt r11, .LBB13_16
.LBB13_11:
	mov r11, r2
	bt r3, .LBB13_13
	mov r11, r1
.LBB13_13:
	lss r1, r2, r0
	bt r1, .LBB13_15
	mov r0, r2
.LBB13_15:
	ldc r1, 104
	add r1, r4, r1
	stw r0, r1[1]
	stw r11, r1[0]
	ldc r0, 112
	mkmsk r1, 1
	st8 r1, r4[r0]
.LBB13_16:
	ldw r6, sp[1]
	ldw r5, sp[2]
	ldw r4, sp[3]
	retsp 4
	.cc_bottom _ZN4padl3ptp18AveragingEstimator8on_delayExx.function
.Lfunc_end13:
	.size	_ZN4padl3ptp18AveragingEstimator8on_delayExx, .Lfunc_end13-_ZN4padl3ptp18AveragingEstimator8on_delayExx

	.section	.cp.rodata.cst4,"aMc",@progbits,4
	.p2align	2
.LCPI14_0:
	.long	4294967294
.LCPI14_1:
	.long	4294967292
	.text
	.globl	_ZN4padl3ptp18AveragingEstimator12median_delayEx
	.p2align	1
	.type	_ZN4padl3ptp18AveragingEstimator12median_delayEx,@function
	.cc_top _ZN4padl3ptp18AveragingEstimator12median_delayEx.function,_ZN4padl3ptp18AveragingEstimator12median_delayEx
	.p2align 2
_ZN4padl3ptp18AveragingEstimator12median_delayEx:
	ENTSP_lu6 16
	stw r4, sp[15]
	stw r5, sp[14]
	stw r6, sp[13]
	stw r7, sp[12]
	stw r8, sp[11]
	stw r9, sp[10]
	ldc r2, 68
	add r3, r0, r2
	ldc r2, 64
	add r0, r0, r2
	ldw r2, r0[0]
	ldc r6, 9
	remu r11, r2, r6
	stw r1, r3[r11]
	add r5, r2, 1
	stw r5, r0[0]
	ldaw r4, sp[1]
	ldc r2, 36
	mov r0, r4
	mov r1, r3
	bl __memcpy_4
	lsu r0, r5, r6
	bt r0, .LBB14_2
	mov r5, r6
.LBB14_2:
	mkmsk r0, 1
	lsu r2, r0, r5
	mov r1, r5
	bt r2, .LBB14_4
	mov r1, r0
.LBB14_4:
	ldc r2, 0
	mkmsk r3, 32
.LBB14_5:
	eq r11, r0, r1
	bt r11, .LBB14_11
	mov r11, r2
.LBB14_7:
	eq r6, r11, r3
	bt r6, .LBB14_9
	ldaw r6, r4[r11]
	ldw r7, r6[1]
	ldw r8, r4[r11]
	lss r9, r7, r8
	bf r9, .LBB14_9
	stw r8, r6[1]
	stw r7, r4[r11]
	sub r11, r11, 1
	bu .LBB14_7
.LBB14_9:
	add r0, r0, 1
	add r2, r2, 1
	bu .LBB14_5
.LBB14_11:
	ldw r0, cp[.LCPI14_0]
	lda16 r0, r0[r5]
	ldw r1, cp[.LCPI14_1]
	and r0, r0, r1
	add r0, r4, r0
	ldw r0, r0[0]
	ashr r1, r0, 32
	ldw r9, sp[10]
	ldw r8, sp[11]
	ldw r7, sp[12]
	ldw r6, sp[13]
	ldw r5, sp[14]
	ldw r4, sp[15]
	retsp 16
	.cc_bottom _ZN4padl3ptp18AveragingEstimator12median_delayEx.function
.Lfunc_end14:
	.size	_ZN4padl3ptp18AveragingEstimator12median_delayEx, .Lfunc_end14-_ZN4padl3ptp18AveragingEstimator12median_delayEx

	.globl	_ZN4padl3ptp17EarliestEstimator13change_masterEv
	.p2align	1
	.type	_ZN4padl3ptp17EarliestEstimator13change_masterEv,@function
	.cc_top _ZN4padl3ptp17EarliestEstimator13change_masterEv.function,_ZN4padl3ptp17EarliestEstimator13change_masterEv
	.p2align 2
_ZN4padl3ptp17EarliestEstimator13change_masterEv:
	ENTSP_lu6 0
	ldc r2, 32
	ldc r1, 0
	st8 r1, r0[r2]
	ldc r2, 64
	add r2, r0, r2
	stw r1, r2[0]
	ldc r2, 72
	add r2, r0, r2
	stw r1, r2[0]
	ldc r2, 144
	ld8u r3, r0[r2]
	eq r3, r3, 1
	bf r3, .LBB15_2
	add r2, r0, r2
	st8 r1, r2[r1]
.LBB15_2:
	ldc r2, 152
	ld8u r3, r0[r2]
	eq r3, r3, 1
	bf r3, .LBB15_4
	add r2, r0, r2
	st8 r1, r2[r1]
.LBB15_4:
	ldc r2, 68
	add r2, r0, r2
	stw r1, r2[0]
	ldc r2, 33
	ld8u r2, r0[r2]
	bt r2, .LBB15_6
	ldw r2, r0[5]
	stw r2, r0[4]
	ldc r2, 52
	add r2, r0, r2
	stw r1, r2[0]
	ldc r2, 56
	add r2, r0, r2
	stw r1, r2[0]
	ldc r2, 60
	add r0, r0, r2
	stw r1, r0[0]
.LBB15_6:
	retsp 0
	.cc_bottom _ZN4padl3ptp17EarliestEstimator13change_masterEv.function
.Lfunc_end15:
	.size	_ZN4padl3ptp17EarliestEstimator13change_masterEv, .Lfunc_end15-_ZN4padl3ptp17EarliestEstimator13change_masterEv

	.globl	_ZN4padl3ptp17EarliestEstimator10drop_tripsEv
	.p2align	1
	.type	_ZN4padl3ptp17EarliestEstimator10drop_tripsEv,@function
	.cc_top _ZN4padl3ptp17EarliestEstimator10drop_tripsEv.function,_ZN4padl3ptp17EarliestEstimator10drop_tripsEv
	.p2align 2
_ZN4padl3ptp17EarliestEstimator10drop_tripsEv:
	ENTSP_lu6 0
	ldc r2, 144
	ld8u r1, r0[r2]
	eq r3, r1, 1
	ldc r1, 0
	bf r3, .LBB16_2
	add r2, r0, r2
	st8 r1, r2[r1]
.LBB16_2:
	ldc r2, 152
	ld8u r3, r0[r2]
	eq r3, r3, 1
	bf r3, .LBB16_4
	add r0, r0, r2
	st8 r1, r0[r1]
.LBB16_4:
	retsp 0
	.cc_bottom _ZN4padl3ptp17EarliestEstimator10drop_tripsEv.function
.Lfunc_end16:
	.size	_ZN4padl3ptp17EarliestEstimator10drop_tripsEv, .Lfunc_end16-_ZN4padl3ptp17EarliestEstimator10drop_tripsEv

	.globl	_ZN4padl3ptp17EarliestEstimator9lose_lockEv
	.p2align	1
	.type	_ZN4padl3ptp17EarliestEstimator9lose_lockEv,@function
	.cc_top _ZN4padl3ptp17EarliestEstimator9lose_lockEv.function,_ZN4padl3ptp17EarliestEstimator9lose_lockEv
	.p2align 2
_ZN4padl3ptp17EarliestEstimator9lose_lockEv:
	ENTSP_lu6 2
	ldc r2, 33
	add r1, r0, r2
	ld8u r2, r0[r2]
	eq r2, r2, 1
	bf r2, .LBB17_3
	ldc r2, 56
	add r2, r0, r2
	ldw r2, r2[0]
	ldc r3, 20
	eq r2, r2, r3
	bf r2, .LBB17_3
	ldw r2, r0[4]
	stw r2, r0[5]
.LBB17_3:
	ldc r2, 0
	st8 r2, r1[r2]
	bl _ZN4padl3ptp17EarliestEstimator13change_masterEv
	retsp 2
	.cc_bottom _ZN4padl3ptp17EarliestEstimator9lose_lockEv.function
.Lfunc_end17:
	.size	_ZN4padl3ptp17EarliestEstimator9lose_lockEv, .Lfunc_end17-_ZN4padl3ptp17EarliestEstimator9lose_lockEv

	.globl	_ZN4padl3ptp17EarliestEstimator9keep_rateEv
	.p2align	1
	.type	_ZN4padl3ptp17EarliestEstimator9keep_rateEv,@function
	.cc_top _ZN4padl3ptp17EarliestEstimator9keep_rateEv.function,_ZN4padl3ptp17EarliestEstimator9keep_rateEv
	.p2align 2
_ZN4padl3ptp17EarliestEstimator9keep_rateEv:
	ENTSP_lu6 0
	ldc r1, 33
	ld8u r1, r0[r1]
	eq r1, r1, 1
	bf r1, .LBB18_3
	ldc r1, 56
	add r1, r0, r1
	ldw r1, r1[0]
	ldc r2, 20
	eq r1, r1, r2
	bf r1, .LBB18_3
	ldw r1, r0[4]
	stw r1, r0[5]
.LBB18_3:
	retsp 0
	.cc_bottom _ZN4padl3ptp17EarliestEstimator9keep_rateEv.function
.Lfunc_end18:
	.size	_ZN4padl3ptp17EarliestEstimator9keep_rateEv, .Lfunc_end18-_ZN4padl3ptp17EarliestEstimator9keep_rateEv

	.globl	_ZNK4padl3ptp17EarliestEstimator3mapEv
	.p2align	1
	.type	_ZNK4padl3ptp17EarliestEstimator3mapEv,@function
	.cc_top _ZNK4padl3ptp17EarliestEstimator3mapEv.function,_ZNK4padl3ptp17EarliestEstimator3mapEv
	.p2align 2
_ZNK4padl3ptp17EarliestEstimator3mapEv:
	ENTSP_lu6 0
	extsp 2
	stw r4, sp[1]
	stw r5, sp[0]
	ldw r2, r1[0]
	ldw r3, r1[1]
	stw r3, r0[1]
	stw r2, r0[0]
	ldw r2, r1[3]
	ldw r3, r1[2]
	ldc r11, 156
	add r11, r1, r11
	ldw r4, r11[1]
	ldw r11, r11[0]
	ldc r5, 0
	ladd r11, r3, r11, r3, r5
	ladd r11, r2, r4, r2, r11
	stw r3, r0[2]
	stw r2, r0[3]
	ldw r1, r1[4]
	stw r1, r0[4]
	ldw r5, sp[0]
	ldw r4, sp[1]
	ldaw sp, sp[2]
	retsp 0
	.cc_bottom _ZNK4padl3ptp17EarliestEstimator3mapEv.function
.Lfunc_end19:
	.size	_ZNK4padl3ptp17EarliestEstimator3mapEv, .Lfunc_end19-_ZNK4padl3ptp17EarliestEstimator3mapEv

	.section	.cp.rodata.cst4,"aMc",@progbits,4
	.p2align	2
.LCPI20_0:
	.long	2147483648
	.text
	.globl	_ZN4padl3ptp17EarliestEstimator5beginExx
	.p2align	1
	.type	_ZN4padl3ptp17EarliestEstimator5beginExx,@function
	.cc_top _ZN4padl3ptp17EarliestEstimator5beginExx.function,_ZN4padl3ptp17EarliestEstimator5beginExx
	.p2align 2
_ZN4padl3ptp17EarliestEstimator5beginExx:
	ENTSP_lu6 0
	extsp 6
	stw r4, sp[4]
	stw r5, sp[3]
	stw r6, sp[2]
	stw r7, sp[1]
	stw r8, sp[0]
	ldw r5, sp[7]
	ldc r4, 32
	mkmsk r11, 1
	st8 r11, r0[r4]
	stw r5, r0[10]
	stw r3, r0[9]
	ldaw r6, r0[11]
	ldc r4, 0
	stw r4, r0[11]
	ldw r7, cp[.LCPI20_0]
	stw r7, r6[1]
	ldc r6, 52
	add r7, r0, r6
	ldw r6, r7[0]
	lss r8, r4, r6
	bt r8, .LBB20_2
	ldw r8, r0[5]
	stw r3, r0[0]
	stw r5, r0[1]
	stw r1, r0[2]
	stw r2, r0[3]
	stw r8, r0[4]
	stw r11, r7[0]
	ldc r1, 156
	add r0, r0, r1
	stw r4, r0[1]
	stw r4, r0[0]
.LBB20_2:
	lss r0, r6, r11
	ldw r8, sp[0]
	ldw r7, sp[1]
	ldw r6, sp[2]
	ldw r5, sp[3]
	ldw r4, sp[4]
	ldaw sp, sp[6]
	retsp 0
	.cc_bottom _ZN4padl3ptp17EarliestEstimator5beginExx.function
.Lfunc_end20:
	.size	_ZN4padl3ptp17EarliestEstimator5beginExx, .Lfunc_end20-_ZN4padl3ptp17EarliestEstimator5beginExx

	.section	.cp.rodata.cst4,"aMc",@progbits,4
	.p2align	2
.LCPI21_0:
	.long	2147483648
	.text
	.globl	_ZN4padl3ptp17EarliestEstimator11open_windowEx
	.p2align	1
	.type	_ZN4padl3ptp17EarliestEstimator11open_windowEx,@function
	.cc_top _ZN4padl3ptp17EarliestEstimator11open_windowEx.function,_ZN4padl3ptp17EarliestEstimator11open_windowEx
	.p2align 2
_ZN4padl3ptp17EarliestEstimator11open_windowEx:
	ENTSP_lu6 0
	ldc r3, 32
	mkmsk r11, 1
	st8 r11, r0[r3]
	stw r2, r0[10]
	stw r1, r0[9]
	ldaw r1, r0[11]
	ldc r2, 0
	stw r2, r0[11]
	ldw r0, cp[.LCPI21_0]
	stw r0, r1[1]
	retsp 0
	.cc_bottom _ZN4padl3ptp17EarliestEstimator11open_windowEx.function
.Lfunc_end21:
	.size	_ZN4padl3ptp17EarliestEstimator11open_windowEx, .Lfunc_end21-_ZN4padl3ptp17EarliestEstimator11open_windowEx

	.section	.cp.rodata.cst4,"aMc",@progbits,4
	.p2align	2
.LCPI22_0:
	.long	1000000000
.LCPI22_1:
	.long	20000000
	.text
	.globl	_ZN4padl3ptp17EarliestEstimator7on_syncExx
	.p2align	1
	.type	_ZN4padl3ptp17EarliestEstimator7on_syncExx,@function
	.cc_top _ZN4padl3ptp17EarliestEstimator7on_syncExx.function,_ZN4padl3ptp17EarliestEstimator7on_syncExx
	.p2align 2
_ZN4padl3ptp17EarliestEstimator7on_syncExx:
	ENTSP_lu6 10
	stw r4, sp[8]
	stw r5, sp[7]
	stw r6, sp[6]
	stw r7, sp[5]
	stw r8, sp[4]
	stw r9, sp[3]
	stw r10, sp[2]
	mov r5, r3
	mov r9, r2
	mov r10, r1
	mov r7, r0
	ldw r6, sp[11]
	ldc r0, 32
	ld8u r0, r7[r0]
	ldc r4, 0
	mov r8, r4
	bt r0, .LBB22_2
	stw r6, sp[1]
	mov r0, r7
	mov r1, r10
	mov r2, r9
	mov r3, r5
	bl _ZN4padl3ptp17EarliestEstimator5beginExx
	mov r8, r0
.LBB22_2:
	mov r0, r7
	mov r1, r5
	mov r2, r6
	bl _ZNK4padl3ptp7TimeMap2atEx
	lsub r0, r10, r10, r0, r4
	lsub r0, r9, r9, r1, r0
	ldaw r0, r7[11]
	ldw r2, r7[11]
	ldw r1, r0[1]
	eq r3, r1, r9
	bt r3, .LBB22_3
	lss r3, r9, r1
	bf r3, .LBB22_6
	bu .LBB22_7
.LBB22_3:
	lsu r3, r10, r2
	bt r3, .LBB22_7
.LBB22_6:
	mov r1, r9
.LBB22_7:
	bt r3, .LBB22_9
	mov r2, r10
.LBB22_9:
	stw r2, r7[11]
	stw r1, r0[1]
	ldw r1, r7[10]
	ldw r0, r7[9]
	lsub r2, r0, r5, r0, r4
	lsub r2, r1, r6, r1, r2
	bt r1, .LBB22_10
	ldw r1, cp[.LCPI22_0]
	lsu r0, r0, r1
	bf r0, .LBB22_13
	bu .LBB22_14
.LBB22_10:
	lss r0, r1, r4
	bt r0, .LBB22_14
.LBB22_13:
	mov r0, r7
	mov r1, r5
	mov r2, r6
	bl _ZN4padl3ptp17EarliestEstimator10end_windowEx
	mov r4, r0
.LBB22_14:
	bf r8, .LBB22_16
	mkmsk r0, 1
	bu .LBB22_23
.LBB22_16:
	ldc r0, 0
	lsub r3, r1, r0, r10, r0
	ashr r2, r9, 32
	bt r2, .LBB22_17
	bf r2, .LBB22_19
.LBB22_20:
	bt r9, .LBB22_22
.LBB22_21:
	ldw r0, cp[.LCPI22_1]
	lsu r0, r1, r0
.LBB22_22:
	and r0, r4, r0
.LBB22_23:
	ldw r10, sp[2]
	ldw r9, sp[3]
	ldw r8, sp[4]
	ldw r7, sp[5]
	ldw r6, sp[6]
	ldw r5, sp[7]
	ldw r4, sp[8]
	retsp 10
.LBB22_17:
	lsub r3, r9, r0, r9, r3
	bt r2, .LBB22_20
.LBB22_19:
	mov r1, r10
	bf r9, .LBB22_21
	bu .LBB22_22
	.cc_bottom _ZN4padl3ptp17EarliestEstimator7on_syncExx.function
.Lfunc_end22:
	.size	_ZN4padl3ptp17EarliestEstimator7on_syncExx, .Lfunc_end22-_ZN4padl3ptp17EarliestEstimator7on_syncExx

	.section	.cp.rodata.cst4,"aMc",@progbits,4
	.p2align	2
.LCPI23_0:
	.long	4292967296
.LCPI23_1:
	.long	20000001
.LCPI23_2:
	.long	2147483648
	.text
	.globl	_ZN4padl3ptp17EarliestEstimator10end_windowEx
	.p2align	1
	.type	_ZN4padl3ptp17EarliestEstimator10end_windowEx,@function
	.cc_top _ZN4padl3ptp17EarliestEstimator10end_windowEx.function,_ZN4padl3ptp17EarliestEstimator10end_windowEx
	.p2align 2
_ZN4padl3ptp17EarliestEstimator10end_windowEx:
	ENTSP_lu6 10
	stw r4, sp[9]
	stw r5, sp[8]
	stw r6, sp[7]
	stw r7, sp[6]
	stw r8, sp[5]
	stw r9, sp[4]
	stw r10, sp[3]
	mov r5, r2
	mov r6, r1
	mov r4, r0
	ldaw r8, r4[11]
	ldw r2, r8[1]
	ldw r1, r4[11]
	stw r1, r4[6]
	stw r2, r4[7]
	bl _ZN4padl3ptp17EarliestEstimator5countEx
	ldw r3, r4[6]
	ldw r0, r4[7]
	mkmsk r1, 32
	eq r2, r0, r1
	bt r2, .LBB23_1
	lss r2, r0, r1
	bu .LBB23_3
.LBB23_1:
	ldw r1, cp[.LCPI23_0]
	lsu r2, r3, r1
.LBB23_3:
	ldc r1, 64
	add r1, r4, r1
	bt r2, .LBB23_4
	ldc r2, 0
	bu .LBB23_6
.LBB23_4:
	ldw r2, r1[0]
	add r2, r2, 1
.LBB23_6:
	stw r2, r1[0]
	sub r1, r2, 1
	mkmsk r7, 1
	lsu r1, r7, r1
	bt r1, .LBB23_8
	ldc r0, 32
	mkmsk r1, 1
	st8 r1, r4[r0]
	stw r6, r4[9]
	stw r5, r4[10]
	ldc r7, 0
	stw r7, r4[11]
	ldw r0, cp[.LCPI23_2]
	stw r0, r8[1]
	bu .LBB23_19
.LBB23_8:
	ldc r1, 60
	add r1, r4, r1
	ldw r1, r1[0]
	ldc r2, 4
	lss r11, r2, r1
	ldc r1, 52
	add r1, r4, r1
	ldw r1, r1[0]
	ldc r2, 20
	eq r9, r1, r2
	ldc r1, 0
	lsub r8, r2, r1, r3, r1
	ashr r10, r0, 32
	bt r10, .LBB23_9
	mov r8, r0
	bu .LBB23_11
.LBB23_9:
	stw r6, sp[2]
	mov r6, r5
	lsub r5, r8, r1, r0, r8
	mov r5, r6
	ldw r6, sp[2]
.LBB23_11:
	and r11, r11, r9
	bt r10, .LBB23_13
	mov r2, r3
.LBB23_13:
	bt r11, .LBB23_17
	bt r8, .LBB23_16
	ldw r1, cp[.LCPI23_1]
	lsu r1, r2, r1
.LBB23_16:
	bf r1, .LBB23_17
	stw r0, sp[1]
	mov r0, r4
	mov r1, r6
	mov r2, r5
	bl _ZN4padl3ptp17EarliestEstimator6followExx
	bu .LBB23_19
.LBB23_17:
	mov r0, r4
	bl _ZN4padl3ptp17EarliestEstimator9lose_lockEv
	ldc r7, 0
.LBB23_19:
	mov r0, r7
	ldw r10, sp[3]
	ldw r9, sp[4]
	ldw r8, sp[5]
	ldw r7, sp[6]
	ldw r6, sp[7]
	ldw r5, sp[8]
	ldw r4, sp[9]
	retsp 10
	.cc_bottom _ZN4padl3ptp17EarliestEstimator10end_windowEx.function
.Lfunc_end23:
	.size	_ZN4padl3ptp17EarliestEstimator10end_windowEx, .Lfunc_end23-_ZN4padl3ptp17EarliestEstimator10end_windowEx

	.globl	_ZNK4padl3ptp17EarliestEstimator10is_settledEv
	.p2align	1
	.type	_ZNK4padl3ptp17EarliestEstimator10is_settledEv,@function
	.cc_top _ZNK4padl3ptp17EarliestEstimator10is_settledEv.function,_ZNK4padl3ptp17EarliestEstimator10is_settledEv
	.p2align 2
_ZNK4padl3ptp17EarliestEstimator10is_settledEv:
	ENTSP_lu6 0
	ldc r1, 72
	add r1, r0, r1
	ldw r1, r1[0]
	ldc r2, 2
	lsu r1, r2, r1
	ldc r2, 68
	add r2, r0, r2
	ldw r2, r2[0]
	mkmsk r3, 3
	lss r2, r3, r2
	or r1, r1, r2
	ldc r2, 52
	add r0, r0, r2
	ldw r0, r0[0]
	ldc r2, 5
	lss r0, r2, r0
	and r0, r0, r1
	retsp 0
	.cc_bottom _ZNK4padl3ptp17EarliestEstimator10is_settledEv.function
.Lfunc_end24:
	.size	_ZNK4padl3ptp17EarliestEstimator10is_settledEv, .Lfunc_end24-_ZNK4padl3ptp17EarliestEstimator10is_settledEv

	.section	.cp.rodata.cst4,"aMc",@progbits,4
	.p2align	2
.LCPI25_0:
	.long	1999999
	.text
	.globl	_ZN4padl3ptp17EarliestEstimator5countEx
	.p2align	1
	.type	_ZN4padl3ptp17EarliestEstimator5countEx,@function
	.cc_top _ZN4padl3ptp17EarliestEstimator5countEx.function,_ZN4padl3ptp17EarliestEstimator5countEx
	.p2align 2
_ZN4padl3ptp17EarliestEstimator5countEx:
	ENTSP_lu6 0
	extsp 2
	stw r4, sp[1]
	stw r5, sp[0]
	ldc r3, 0
	lsub r5, r11, r3, r1, r3
	ashr r4, r2, 32
	bt r4, .LBB25_1
	bf r4, .LBB25_3
.LBB25_4:
	bt r2, .LBB25_5
.LBB25_6:
	ldw r1, cp[.LCPI25_0]
	lsu r2, r1, r11
	bu .LBB25_7
.LBB25_1:
	lsub r5, r2, r3, r2, r5
	bt r4, .LBB25_4
.LBB25_3:
	mov r11, r1
	bf r2, .LBB25_6
.LBB25_5:
	eq r1, r2, 0
	eq r2, r1, 0
.LBB25_7:
	ldc r1, 56
	add r1, r0, r1
	bt r2, .LBB25_11
	ldw r2, r1[0]
	ldc r11, 19
	lss r4, r2, r11
	bt r4, .LBB25_10
	mov r2, r11
.LBB25_10:
	add r2, r2, 1
	stw r2, r1[0]
	ldc r1, 60
	add r0, r0, r1
	stw r3, r0[0]
	bu .LBB25_15
.LBB25_11:
	stw r3, r1[0]
	ldc r1, 60
	add r1, r0, r1
	ldw r2, r1[0]
	add r2, r2, 1
	stw r2, r1[0]
	ldc r1, 144
	ld8u r2, r0[r1]
	eq r2, r2, 1
	bf r2, .LBB25_13
	add r1, r0, r1
	st8 r3, r1[r3]
.LBB25_13:
	ldc r1, 152
	ld8u r2, r0[r1]
	eq r2, r2, 1
	bf r2, .LBB25_15
	add r0, r0, r1
	st8 r3, r0[r3]
.LBB25_15:
	ldw r5, sp[0]
	ldw r4, sp[1]
	ldaw sp, sp[2]
	retsp 0
	.cc_bottom _ZN4padl3ptp17EarliestEstimator5countEx.function
.Lfunc_end25:
	.size	_ZN4padl3ptp17EarliestEstimator5countEx, .Lfunc_end25-_ZN4padl3ptp17EarliestEstimator5countEx

	.section	.cp.rodata.cst4,"aMc",@progbits,4
	.p2align	2
.LCPI26_0:
	.long	20000000
	.text
	.globl	_ZNK4padl3ptp17EarliestEstimator7is_stepEx
	.p2align	1
	.type	_ZNK4padl3ptp17EarliestEstimator7is_stepEx,@function
	.cc_top _ZNK4padl3ptp17EarliestEstimator7is_stepEx.function,_ZNK4padl3ptp17EarliestEstimator7is_stepEx
	.p2align 2
_ZNK4padl3ptp17EarliestEstimator7is_stepEx:
	ENTSP_lu6 0
	extsp 2
	stw r4, sp[0]
	ldc r3, 60
	add r3, r0, r3
	ldw r3, r3[0]
	ldc r11, 5
	lss r3, r3, r11
	bt r3, .LBB26_3
	ldc r3, 52
	add r0, r0, r3
	ldw r0, r0[0]
	ldc r3, 20
	eq r0, r0, r3
	bf r0, .LBB26_3
	mkmsk r0, 1
	bu .LBB26_10
.LBB26_3:
	ldc r11, 0
	lsub r4, r0, r11, r1, r11
	ashr r3, r2, 32
	bt r3, .LBB26_4
	bf r3, .LBB26_6
.LBB26_7:
	bt r2, .LBB26_8
.LBB26_9:
	ldw r1, cp[.LCPI26_0]
	lsu r0, r1, r0
	bu .LBB26_10
.LBB26_4:
	lsub r11, r2, r11, r2, r4
	bt r3, .LBB26_7
.LBB26_6:
	mov r0, r1
	bf r2, .LBB26_9
.LBB26_8:
	eq r0, r2, 0
	eq r0, r0, 0
.LBB26_10:
	ldw r4, sp[0]
	ldaw sp, sp[2]
	retsp 0
	.cc_bottom _ZNK4padl3ptp17EarliestEstimator7is_stepEx.function
.Lfunc_end26:
	.size	_ZNK4padl3ptp17EarliestEstimator7is_stepEx, .Lfunc_end26-_ZNK4padl3ptp17EarliestEstimator7is_stepEx

	.section	.cp.rodata.cst4,"aMc",@progbits,4
	.p2align	2
.LCPI27_0:
	.long	4292967296
	.text
	.globl	_ZN4padl3ptp17EarliestEstimator7is_lateEx
	.p2align	1
	.type	_ZN4padl3ptp17EarliestEstimator7is_lateEx,@function
	.cc_top _ZN4padl3ptp17EarliestEstimator7is_lateEx.function,_ZN4padl3ptp17EarliestEstimator7is_lateEx
	.p2align 2
_ZN4padl3ptp17EarliestEstimator7is_lateEx:
	ENTSP_lu6 0
	mkmsk r3, 32
	eq r11, r2, r3
	bt r11, .LBB27_1
	lss r1, r2, r3
	bu .LBB27_3
.LBB27_1:
	ldw r2, cp[.LCPI27_0]
	lsu r1, r1, r2
.LBB27_3:
	ldc r2, 64
	add r0, r0, r2
	bt r1, .LBB27_4
	ldc r1, 0
	bu .LBB27_6
.LBB27_4:
	ldw r1, r0[0]
	add r1, r1, 1
.LBB27_6:
	stw r1, r0[0]
	sub r0, r1, 1
	ldc r1, 2
	lsu r0, r0, r1
	retsp 0
	.cc_bottom _ZN4padl3ptp17EarliestEstimator7is_lateEx.function
.Lfunc_end27:
	.size	_ZN4padl3ptp17EarliestEstimator7is_lateEx, .Lfunc_end27-_ZN4padl3ptp17EarliestEstimator7is_lateEx

	.section	.cp.rodata.cst4,"aMc",@progbits,4
	.p2align	2
.LCPI28_0:
	.long	1999999
	.text
	.globl	_ZN4padl3ptp17EarliestEstimator6followExx
	.p2align	1
	.type	_ZN4padl3ptp17EarliestEstimator6followExx,@function
	.cc_top _ZN4padl3ptp17EarliestEstimator6followExx.function,_ZN4padl3ptp17EarliestEstimator6followExx
	.p2align 2
_ZN4padl3ptp17EarliestEstimator6followExx:
	ENTSP_lu6 8
	stw r4, sp[7]
	stw r5, sp[6]
	stw r6, sp[5]
	stw r7, sp[4]
	stw r8, sp[3]
	stw r9, sp[2]
	mov r5, r3
	mov r6, r2
	mov r7, r1
	mov r4, r0
	ldw r9, sp[9]
	ldc r8, 33
	ld8u r0, r4[r8]
	eq r0, r0, 1
	bf r0, .LBB28_3
	ldc r0, 56
	add r0, r4, r0
	ldw r0, r0[0]
	ldc r1, 20
	eq r0, r0, r1
	bf r0, .LBB28_3
	ldw r0, r4[4]
	stw r0, r4[5]
.LBB28_3:
	mov r0, r4
	bl _ZN4padl3ptp17EarliestEstimator9use_tripsEv
	stw r9, sp[1]
	mov r0, r4
	mov r1, r7
	mov r2, r6
	mov r3, r5
	bl _ZN4padl3ptp17EarliestEstimator5steerExx
	ldc r6, 0
	lsub r2, r0, r6, r5, r6
	ashr r1, r9, 32
	bt r1, .LBB28_4
	bf r1, .LBB28_6
.LBB28_7:
	bt r9, .LBB28_8
.LBB28_9:
	ldw r1, cp[.LCPI28_0]
	lsu r1, r1, r0
	bu .LBB28_10
.LBB28_4:
	lsub r2, r9, r6, r9, r2
	bt r1, .LBB28_7
.LBB28_6:
	mov r0, r5
	bf r9, .LBB28_9
.LBB28_8:
	eq r0, r9, 0
	eq r1, r0, 0
.LBB28_10:
	add r5, r4, r8
	mov r0, r6
	bt r1, .LBB28_14
	ldc r0, 0
	ld8u r0, r5[r0]
	bf r0, .LBB28_13
	mkmsk r0, 1
	bu .LBB28_14
.LBB28_13:
	mov r0, r4
	bl _ZNK4padl3ptp17EarliestEstimator10is_settledEv
.LBB28_14:
	st8 r0, r5[r6]
	ldw r9, sp[2]
	ldw r8, sp[3]
	ldw r7, sp[4]
	ldw r6, sp[5]
	ldw r5, sp[6]
	ldw r4, sp[7]
	retsp 8
	.cc_bottom _ZN4padl3ptp17EarliestEstimator6followExx.function
.Lfunc_end28:
	.size	_ZN4padl3ptp17EarliestEstimator6followExx, .Lfunc_end28-_ZN4padl3ptp17EarliestEstimator6followExx

	.globl	_ZN4padl3ptp17EarliestEstimator9use_tripsEv
	.p2align	1
	.type	_ZN4padl3ptp17EarliestEstimator9use_tripsEv,@function
	.cc_top _ZN4padl3ptp17EarliestEstimator9use_tripsEv.function,_ZN4padl3ptp17EarliestEstimator9use_tripsEv
	.p2align 2
_ZN4padl3ptp17EarliestEstimator9use_tripsEv:
	ENTSP_lu6 4
	stw r4, sp[2]
	stw r5, sp[1]
	ldc r1, 148
	add r2, r0, r1
	ldc r1, 140
	add r1, r0, r1
	ldw r3, r1[0]
	ldw r11, r1[1]
	mov r1, r11
	zext r1, 1
	bf r1, .LBB29_2
	ldc r1, 144
	ldc r4, 0
	st8 r4, r0[r1]
.LBB29_2:
	ldw r1, r2[0]
	ldw r4, r2[1]
	ldc r5, 4
	st8 r11, r2[r5]
	stw r3, r2[0]
	zext r4, 1
	bf r4, .LBB29_7
	ldc r2, 56
	add r2, r0, r2
	ldw r3, r2[0]
	ldc r2, 20
	eq r3, r3, r2
	bt r3, .LBB29_6
	ldc r3, 72
	add r3, r0, r3
	ldw r3, r3[0]
	mkmsk r11, 2
	lsu r3, r3, r11
	bt r3, .LBB29_6
	ldc r3, 52
	add r3, r0, r3
	ldw r3, r3[0]
	eq r2, r3, r2
	bt r2, .LBB29_7
.LBB29_6:
	bl _ZN4padl3ptp17EarliestEstimator8add_tripEl
.LBB29_7:
	ldw r5, sp[1]
	ldw r4, sp[2]
	retsp 4
	.cc_bottom _ZN4padl3ptp17EarliestEstimator9use_tripsEv.function
.Lfunc_end29:
	.size	_ZN4padl3ptp17EarliestEstimator9use_tripsEv, .Lfunc_end29-_ZN4padl3ptp17EarliestEstimator9use_tripsEv

	.section	.cp.rodata.cst4,"aMc",@progbits,4
	.p2align	2
.LCPI30_0:
	.long	3115098112
.LCPI30_1:
	.long	1000000
.LCPI30_2:
	.long	2108287
.LCPI30_3:
	.long	16777216
.LCPI30_4:
	.long	66234
.LCPI30_5:
	.long	4194304
.LCPI30_6:
	.long	1000000000
.LCPI30_7:
	.long	34359738
.LCPI30_8:
	.long	4260607558
.LCPI30_9:
	.long	2147483648
	.text
	.globl	_ZN4padl3ptp17EarliestEstimator5steerExx
	.p2align	1
	.type	_ZN4padl3ptp17EarliestEstimator5steerExx,@function
	.cc_top _ZN4padl3ptp17EarliestEstimator5steerExx.function,_ZN4padl3ptp17EarliestEstimator5steerExx
	.p2align 2
_ZN4padl3ptp17EarliestEstimator5steerExx:
	ENTSP_lu6 14
	stw r4, sp[12]
	stw r5, sp[11]
	stw r6, sp[10]
	stw r7, sp[9]
	stw r8, sp[8]
	stw r9, sp[7]
	stw r10, sp[6]
	stw r3, sp[2]
	mov r4, r0
	ldc r0, 52
	add r5, r4, r0
	ldw r3, r4[10]
	ldw r0, r4[9]
	ldc r7, 0
	stw r1, sp[5]
	lsub r1, r0, r1, r0, r7
	stw r2, sp[4]
	lsub r2, r1, r2, r3, r1
	ldw r3, cp[.LCPI30_0]
	mkmsk r2, 2
	eq r11, r1, 3
	bt r11, .LBB30_1
	lss r11, r1, r2
	bu .LBB30_3
.LBB30_1:
	lsu r11, r0, r3
.LBB30_3:
	stw r5, sp[3]
	ldw r5, r5[0]
	ldc r6, 20
	bt r11, .LBB30_5
	mov r0, r3
.LBB30_5:
	lss r8, r5, r6
	bt r11, .LBB30_7
	mov r1, r2
.LBB30_7:
	ldw r2, cp[.LCPI30_1]
	mov r3, r7
	bl __divdi3
	mov r5, r0
	mov r6, r1
	ldw r1, cp[.LCPI30_3]
	bt r8, .LBB30_9
	ldw r1, cp[.LCPI30_2]
.LBB30_9:
	lmul r2, r0, r5, r1, r7, r7
	mul r1, r6, r1
	add r1, r2, r1
	ldc r10, 1000
	mov r2, r10
	mov r3, r7
	bl __divdi3
	mov r9, r0
	bt r1, .LBB30_10
	ldw r0, cp[.LCPI30_3]
	lsu r0, r9, r0
	bf r0, .LBB30_13
	bu .LBB30_14
.LBB30_10:
	lss r0, r1, r7
	bt r0, .LBB30_14
.LBB30_13:
	mov r1, r7
.LBB30_14:
	stw r1, sp[1]
	bt r0, .LBB30_16
	ldw r9, cp[.LCPI30_3]
.LBB30_16:
	ldw r1, cp[.LCPI30_5]
	bt r8, .LBB30_18
	ldw r1, cp[.LCPI30_4]
.LBB30_18:
	lmul r2, r0, r5, r1, r7, r7
	mul r1, r6, r1
	add r1, r2, r1
	mov r2, r10
	mov r3, r7
	bl __divdi3
	bt r1, .LBB30_19
	ldw r2, cp[.LCPI30_5]
	lsu r2, r0, r2
	bf r2, .LBB30_22
	bu .LBB30_23
.LBB30_19:
	lss r2, r1, r7
	bt r2, .LBB30_23
.LBB30_22:
	mov r1, r7
.LBB30_23:
	mov r10, r7
	ldw r8, sp[15]
	bt r2, .LBB30_25
	ldw r0, cp[.LCPI30_5]
.LBB30_25:
	ldw r5, r4[4]
	ashr r6, r5, 32
	ldw r7, sp[2]
	lmul r2, r3, r7, r0, r10, r10
	mul r1, r7, r1
	lmul r0, r1, r8, r0, r2, r1
	ldc r0, 12
	shl r1, r1, r0
	ldc r2, 20
	shr r2, r3, r2
	or r1, r1, r2
	shl r0, r3, r0
	ldw r2, cp[.LCPI30_6]
	mov r3, r10
	bl __divdi3
	ladd r0, r5, r0, r5, r10
	ladd r0, r6, r1, r6, r0
	mov r0, r4
	ldw r1, sp[5]
	ldw r2, sp[4]
	bl _ZNK4padl3ptp7TimeMap2atEx
	lmul r2, r3, r9, r7, r10, r10
	mul r3, r9, r8
	add r2, r2, r3
	ldw r11, sp[1]
	mul r11, r11, r7
	add r2, r2, r11
	ashr r2, r2, 32
	shr r2, r2, 8
	mov r8, r10
	maccu r8, r2, r9, r7
	add r9, r8, r3
	ldw r3, cp[.LCPI30_7]
	bt r6, .LBB30_26
	lsu r8, r5, r3
	bu .LBB30_28
.LBB30_26:
	lss r8, r6, r10
.LBB30_28:
	add r11, r9, r11
	bt r8, .LBB30_30
	mov r6, r10
.LBB30_30:
	shr r2, r2, 24
	shl r9, r11, 8
	bt r8, .LBB30_32
	mov r5, r3
.LBB30_32:
	or r3, r2, r9
	ashr r11, r11, 24
	ldw r2, cp[.LCPI30_8]
	mkmsk r8, 32
	eq r8, r6, r8
	bt r8, .LBB30_33
	ashr r6, r6, 32
	eq r6, r6, 0
	bu .LBB30_35
.LBB30_33:
	lsu r6, r2, r5
.LBB30_35:
	ladd r3, r0, r3, r0, r10
	ladd r3, r1, r11, r1, r3
	bt r6, .LBB30_37
	mov r5, r2
.LBB30_37:
	ldw r2, sp[4]
	stw r2, r4[1]
	ldw r2, sp[5]
	stw r2, r4[0]
	stw r0, r4[2]
	stw r1, r4[3]
	stw r5, r4[4]
	ldw r3, sp[3]
	ldw r0, r3[0]
	ldc r1, 19
	lss r2, r0, r1
	bt r2, .LBB30_39
	mov r0, r1
.LBB30_39:
	add r0, r0, 1
	stw r0, r3[0]
	ldc r0, 32
	mkmsk r1, 1
	st8 r1, r4[r0]
	ldw r0, sp[4]
	stw r0, r4[10]
	ldw r0, sp[5]
	stw r0, r4[9]
	ldaw r0, r4[11]
	ldw r1, cp[.LCPI30_9]
	stw r1, r0[1]
	stw r10, r4[11]
	ldw r10, sp[6]
	ldw r9, sp[7]
	ldw r8, sp[8]
	ldw r7, sp[9]
	ldw r6, sp[10]
	ldw r5, sp[11]
	ldw r4, sp[12]
	retsp 14
	.cc_bottom _ZN4padl3ptp17EarliestEstimator5steerExx.function
.Lfunc_end30:
	.size	_ZN4padl3ptp17EarliestEstimator5steerExx, .Lfunc_end30-_ZN4padl3ptp17EarliestEstimator5steerExx

	.section	.cp.rodata.cst4,"aMc",@progbits,4
	.p2align	2
.LCPI31_0:
	.long	200000000
	.text
	.globl	_ZN4padl3ptp17EarliestEstimator8on_delayExx
	.p2align	1
	.type	_ZN4padl3ptp17EarliestEstimator8on_delayExx,@function
	.cc_top _ZN4padl3ptp17EarliestEstimator8on_delayExx.function,_ZN4padl3ptp17EarliestEstimator8on_delayExx
	.p2align 2
_ZN4padl3ptp17EarliestEstimator8on_delayExx:
	ENTSP_lu6 4
	stw r4, sp[3]
	stw r5, sp[2]
	stw r6, sp[1]
	mov r5, r2
	mov r6, r1
	mov r4, r0
	ldc r0, 32
	ld8u r0, r4[r0]
	eq r0, r0, 1
	bf r0, .LBB31_15
	ldw r2, sp[5]
	mov r0, r4
	mov r1, r3
	bl _ZNK4padl3ptp7TimeMap2atEx
	ldc r2, 0
	lsub r3, r0, r6, r0, r2
	lsub r3, r1, r5, r1, r3
	lsub r5, r3, r2, r0, r2
	ashr r11, r1, 32
	bt r11, .LBB31_2
	bf r11, .LBB31_4
.LBB31_5:
	bt r1, .LBB31_6
.LBB31_7:
	ldw r1, cp[.LCPI31_0]
	lsu r1, r1, r3
	bf r1, .LBB31_9
	bu .LBB31_15
.LBB31_2:
	lsub r5, r1, r2, r1, r5
	bt r11, .LBB31_5
.LBB31_4:
	mov r3, r0
	bf r1, .LBB31_7
.LBB31_6:
	eq r1, r1, 0
	eq r1, r1, 0
	bt r1, .LBB31_15
.LBB31_9:
	ldc r1, 68
	add r1, r4, r1
	stw r2, r1[0]
	ldc r1, 52
	add r1, r4, r1
	ldw r1, r1[0]
	ldc r2, 6
	lss r1, r1, r2
	bt r1, .LBB31_15
	ldc r1, 140
	add r2, r4, r1
	ldc r1, 144
	ld8u r11, r4[r1]
	ldw r3, r2[0]
	lss r5, r3, r0
	bt r5, .LBB31_12
	mov r3, r0
.LBB31_12:
	bt r11, .LBB31_14
	mov r3, r0
.LBB31_14:
	stw r3, r2[0]
	mkmsk r0, 1
	st8 r0, r4[r1]
.LBB31_15:
	ldw r6, sp[1]
	ldw r5, sp[2]
	ldw r4, sp[3]
	retsp 4
	.cc_bottom _ZN4padl3ptp17EarliestEstimator8on_delayExx.function
.Lfunc_end31:
	.size	_ZN4padl3ptp17EarliestEstimator8on_delayExx, .Lfunc_end31-_ZN4padl3ptp17EarliestEstimator8on_delayExx

	.section	.cp.rodata.cst4,"aMc",@progbits,4
	.p2align	2
.LCPI32_0:
	.long	4294967292
	.text
	.globl	_ZN4padl3ptp17EarliestEstimator8add_tripEl
	.p2align	1
	.type	_ZN4padl3ptp17EarliestEstimator8add_tripEl,@function
	.cc_top _ZN4padl3ptp17EarliestEstimator8add_tripEl.function,_ZN4padl3ptp17EarliestEstimator8add_tripEl
	.p2align 2
_ZN4padl3ptp17EarliestEstimator8add_tripEl:
	ENTSP_lu6 0
	extsp 2
	stw r4, sp[0]
	ldc r2, 76
	add r2, r0, r2
	ldc r3, 72
	add r11, r0, r3
	ldw r3, r11[0]
	mov r4, r3
	zext r4, 4
	stw r1, r2[r4]
	add r3, r3, 1
	stw r3, r11[0]
	mkmsk r1, 2
	lsu r1, r3, r1
	bt r1, .LBB32_11
	ldc r1, 16
	lsu r11, r3, r1
	bt r11, .LBB32_3
	mov r3, r1
.LBB32_3:
	ldw r1, r2[0]
	ldc r2, 80
	add r2, r0, r2
	ldw r11, cp[.LCPI32_0]
	ldaw r3, r11[r3]
	bf r3, .LBB32_8
.LBB32_5:
	ldw r11, r2[0]
	lss r4, r11, r1
	bt r4, .LBB32_7
	mov r11, r1
.LBB32_7:
	add r2, r2, 4
	sub r3, r3, 4
	mov r1, r11
	bt r3, .LBB32_5
.LBB32_8:
	ldc r2, 0
	lss r3, r2, r1
	bt r3, .LBB32_10
	mov r1, r2
.LBB32_10:
	shr r1, r1, 1
	ldc r3, 156
	add r0, r0, r3
	stw r2, r0[1]
	stw r1, r0[0]
.LBB32_11:
	ldw r4, sp[0]
	ldaw sp, sp[2]
	retsp 0
	.cc_bottom _ZN4padl3ptp17EarliestEstimator8add_tripEl.function
.Lfunc_end32:
	.size	_ZN4padl3ptp17EarliestEstimator8add_tripEl, .Lfunc_end32-_ZN4padl3ptp17EarliestEstimator8add_tripEl

	.section	.cp.rodata.cst4,"aMc",@progbits,4
	.p2align	2
.LCPI33_0:
	.long	8388608
.LCPI33_1:
	.long	4286578687
.LCPI33_2:
	.long	4286578688
.LCPI33_3:
	.long	1048575
	.text
	.weak	_ZNK4padl3ptp7TimeMap6gainedEx
	.p2align	1
	.type	_ZNK4padl3ptp7TimeMap6gainedEx,@function
	.cc_top _ZNK4padl3ptp7TimeMap6gainedEx.function,_ZNK4padl3ptp7TimeMap6gainedEx
	.p2align 2
_ZNK4padl3ptp7TimeMap6gainedEx:
	ENTSP_lu6 0
	extsp 4
	stw r4, sp[2]
	stw r5, sp[1]
	stw r6, sp[0]
	ldw r11, cp[.LCPI33_0]
	lss r4, r2, r11
	ldc r3, 0
	bt r4, .LBB33_2
	mov r1, r3
.LBB33_2:
	bt r4, .LBB33_4
	mov r2, r11
.LBB33_4:
	ldw r11, cp[.LCPI33_2]
	eq r4, r2, r11
	bt r4, .LBB33_5
	ldw r4, cp[.LCPI33_1]
	lss r4, r4, r2
	bf r4, .LBB33_8
	bu .LBB33_9
.LBB33_5:
	mkmsk r4, 1
	bt r4, .LBB33_9
.LBB33_8:
	mov r1, r3
.LBB33_9:
	bt r4, .LBB33_11
	mov r2, r11
.LBB33_11:
	ldc r11, 12
	shl r11, r2, r11
	ldc r4, 20
	shr r5, r1, r4
	or r11, r5, r11
	ashr r2, r2, r4
	ldw r0, r0[4]
	ashr r4, r0, 32
	lmul r5, r6, r11, r0, r3, r3
	mul r11, r11, r4
	lmul r2, r11, r2, r0, r5, r11
	ashr r2, r11, 16
	shl r11, r11, 16
	shr r4, r6, 16
	or r11, r4, r11
	ldw r4, cp[.LCPI33_3]
	and r1, r1, r4
	mov r4, r3
	mov r5, r3
	maccs r4, r5, r1, r0
	ashr r1, r4, 32
	ashr r0, r4, 4
	ladd r3, r0, r11, r0, r3
	ladd r2, r1, r2, r1, r3
	ldw r6, sp[0]
	ldw r5, sp[1]
	ldw r4, sp[2]
	ldaw sp, sp[4]
	retsp 0
	.cc_bottom _ZNK4padl3ptp7TimeMap6gainedEx.function
.Lfunc_end33:
	.size	_ZNK4padl3ptp7TimeMap6gainedEx, .Lfunc_end33-_ZNK4padl3ptp7TimeMap6gainedEx

	.globl	_ZN4padl3ptp18AveragingEstimator13change_masterEv.nstackwords
	.weak	_ZN4padl3ptp18AveragingEstimator13change_masterEv.nstackwords
	.set	_ZN4padl3ptp18AveragingEstimator13change_masterEv.nstackwords,0
	.globl	_ZN4padl3ptp18AveragingEstimator13change_masterEv.maxcores
	.weak	_ZN4padl3ptp18AveragingEstimator13change_masterEv.maxcores
	.set	_ZN4padl3ptp18AveragingEstimator13change_masterEv.maxcores,1
	.globl	_ZN4padl3ptp18AveragingEstimator13change_masterEv.maxtimers
	.weak	_ZN4padl3ptp18AveragingEstimator13change_masterEv.maxtimers
	.set	_ZN4padl3ptp18AveragingEstimator13change_masterEv.maxtimers,0
	.globl	_ZN4padl3ptp18AveragingEstimator13change_masterEv.maxchanends
	.weak	_ZN4padl3ptp18AveragingEstimator13change_masterEv.maxchanends
	.set	_ZN4padl3ptp18AveragingEstimator13change_masterEv.maxchanends,0
	.globl	_ZN4padl3ptp18AveragingEstimator11forget_rateEv.nstackwords
	.weak	_ZN4padl3ptp18AveragingEstimator11forget_rateEv.nstackwords
	.set	_ZN4padl3ptp18AveragingEstimator11forget_rateEv.nstackwords,0
	.globl	_ZN4padl3ptp18AveragingEstimator11forget_rateEv.maxcores
	.weak	_ZN4padl3ptp18AveragingEstimator11forget_rateEv.maxcores
	.set	_ZN4padl3ptp18AveragingEstimator11forget_rateEv.maxcores,1
	.globl	_ZN4padl3ptp18AveragingEstimator11forget_rateEv.maxtimers
	.weak	_ZN4padl3ptp18AveragingEstimator11forget_rateEv.maxtimers
	.set	_ZN4padl3ptp18AveragingEstimator11forget_rateEv.maxtimers,0
	.globl	_ZN4padl3ptp18AveragingEstimator11forget_rateEv.maxchanends
	.weak	_ZN4padl3ptp18AveragingEstimator11forget_rateEv.maxchanends
	.set	_ZN4padl3ptp18AveragingEstimator11forget_rateEv.maxchanends,0
	.globl	_ZN4padl3ptp18AveragingEstimator9lose_lockEv.nstackwords
	.weak	_ZN4padl3ptp18AveragingEstimator9lose_lockEv.nstackwords
	.set	_ZN4padl3ptp18AveragingEstimator9lose_lockEv.nstackwords,((memset.nstackwords) + 2)
	.globl	_ZN4padl3ptp18AveragingEstimator9lose_lockEv.maxcores
	.weak	_ZN4padl3ptp18AveragingEstimator9lose_lockEv.maxcores
	.set	_ZN4padl3ptp18AveragingEstimator9lose_lockEv.maxcores,memset.maxcores $M 1
	.globl	_ZN4padl3ptp18AveragingEstimator9lose_lockEv.maxtimers
	.weak	_ZN4padl3ptp18AveragingEstimator9lose_lockEv.maxtimers
	.set	_ZN4padl3ptp18AveragingEstimator9lose_lockEv.maxtimers,memset.maxtimers $M 0
	.globl	_ZN4padl3ptp18AveragingEstimator9lose_lockEv.maxchanends
	.weak	_ZN4padl3ptp18AveragingEstimator9lose_lockEv.maxchanends
	.set	_ZN4padl3ptp18AveragingEstimator9lose_lockEv.maxchanends,memset.maxchanends $M 0
	.globl	_ZN4padl3ptp18AveragingEstimator8is_strayEv.nstackwords
	.weak	_ZN4padl3ptp18AveragingEstimator8is_strayEv.nstackwords
	.set	_ZN4padl3ptp18AveragingEstimator8is_strayEv.nstackwords,((_ZN4padl3ptp18AveragingEstimator9lose_lockEv.nstackwords) + 4)
	.globl	_ZN4padl3ptp18AveragingEstimator8is_strayEv.maxcores
	.weak	_ZN4padl3ptp18AveragingEstimator8is_strayEv.maxcores
	.set	_ZN4padl3ptp18AveragingEstimator8is_strayEv.maxcores,_ZN4padl3ptp18AveragingEstimator9lose_lockEv.maxcores $M 1
	.globl	_ZN4padl3ptp18AveragingEstimator8is_strayEv.maxtimers
	.weak	_ZN4padl3ptp18AveragingEstimator8is_strayEv.maxtimers
	.set	_ZN4padl3ptp18AveragingEstimator8is_strayEv.maxtimers,_ZN4padl3ptp18AveragingEstimator9lose_lockEv.maxtimers $M 0
	.globl	_ZN4padl3ptp18AveragingEstimator8is_strayEv.maxchanends
	.weak	_ZN4padl3ptp18AveragingEstimator8is_strayEv.maxchanends
	.set	_ZN4padl3ptp18AveragingEstimator8is_strayEv.maxchanends,_ZN4padl3ptp18AveragingEstimator9lose_lockEv.maxchanends $M 0
	.globl	_ZN4padl3ptp18AveragingEstimator7on_syncExx.nstackwords
	.weak	_ZN4padl3ptp18AveragingEstimator7on_syncExx.nstackwords
	.set	_ZN4padl3ptp18AveragingEstimator7on_syncExx.nstackwords,((_ZN4padl3ptp18AveragingEstimator11update_rateExx.nstackwords $M _ZN4padl3ptp18AveragingEstimator12update_delayEv.nstackwords $M _ZN4padl3ptp18AveragingEstimator8is_strayEv.nstackwords $M _ZNK4padl3ptp7TimeMap2atEx.nstackwords) + 12)
	.globl	_ZN4padl3ptp18AveragingEstimator7on_syncExx.maxcores
	.weak	_ZN4padl3ptp18AveragingEstimator7on_syncExx.maxcores
	.set	_ZN4padl3ptp18AveragingEstimator7on_syncExx.maxcores,_ZN4padl3ptp18AveragingEstimator11update_rateExx.maxcores $M _ZN4padl3ptp18AveragingEstimator12update_delayEv.maxcores $M _ZN4padl3ptp18AveragingEstimator8is_strayEv.maxcores $M _ZNK4padl3ptp7TimeMap2atEx.maxcores $M 1
	.globl	_ZN4padl3ptp18AveragingEstimator7on_syncExx.maxtimers
	.weak	_ZN4padl3ptp18AveragingEstimator7on_syncExx.maxtimers
	.set	_ZN4padl3ptp18AveragingEstimator7on_syncExx.maxtimers,_ZN4padl3ptp18AveragingEstimator11update_rateExx.maxtimers $M _ZN4padl3ptp18AveragingEstimator12update_delayEv.maxtimers $M _ZN4padl3ptp18AveragingEstimator8is_strayEv.maxtimers $M _ZNK4padl3ptp7TimeMap2atEx.maxtimers $M 0
	.globl	_ZN4padl3ptp18AveragingEstimator7on_syncExx.maxchanends
	.weak	_ZN4padl3ptp18AveragingEstimator7on_syncExx.maxchanends
	.set	_ZN4padl3ptp18AveragingEstimator7on_syncExx.maxchanends,_ZN4padl3ptp18AveragingEstimator11update_rateExx.maxchanends $M _ZN4padl3ptp18AveragingEstimator12update_delayEv.maxchanends $M _ZN4padl3ptp18AveragingEstimator8is_strayEv.maxchanends $M _ZNK4padl3ptp7TimeMap2atEx.maxchanends $M 0
	.globl	_ZNK4padl3ptp7TimeMap2atEx.nstackwords
	.weak	_ZNK4padl3ptp7TimeMap2atEx.nstackwords
	.set	_ZNK4padl3ptp7TimeMap2atEx.nstackwords,((_ZNK4padl3ptp7TimeMap6gainedEx.nstackwords) + 4)
	.globl	_ZNK4padl3ptp7TimeMap2atEx.maxcores
	.weak	_ZNK4padl3ptp7TimeMap2atEx.maxcores
	.set	_ZNK4padl3ptp7TimeMap2atEx.maxcores,_ZNK4padl3ptp7TimeMap6gainedEx.maxcores $M 1
	.globl	_ZNK4padl3ptp7TimeMap2atEx.maxtimers
	.weak	_ZNK4padl3ptp7TimeMap2atEx.maxtimers
	.set	_ZNK4padl3ptp7TimeMap2atEx.maxtimers,_ZNK4padl3ptp7TimeMap6gainedEx.maxtimers $M 0
	.globl	_ZNK4padl3ptp7TimeMap2atEx.maxchanends
	.weak	_ZNK4padl3ptp7TimeMap2atEx.maxchanends
	.set	_ZNK4padl3ptp7TimeMap2atEx.maxchanends,_ZNK4padl3ptp7TimeMap6gainedEx.maxchanends $M 0
	.globl	_ZN4padl3ptp18AveragingEstimator11update_rateExx.nstackwords
	.weak	_ZN4padl3ptp18AveragingEstimator11update_rateExx.nstackwords
	.set	_ZN4padl3ptp18AveragingEstimator11update_rateExx.nstackwords,((_ZN4padl3ptp18AveragingEstimator7compareExx.nstackwords) + 10)
	.globl	_ZN4padl3ptp18AveragingEstimator11update_rateExx.maxcores
	.weak	_ZN4padl3ptp18AveragingEstimator11update_rateExx.maxcores
	.set	_ZN4padl3ptp18AveragingEstimator11update_rateExx.maxcores,_ZN4padl3ptp18AveragingEstimator7compareExx.maxcores $M 1
	.globl	_ZN4padl3ptp18AveragingEstimator11update_rateExx.maxtimers
	.weak	_ZN4padl3ptp18AveragingEstimator11update_rateExx.maxtimers
	.set	_ZN4padl3ptp18AveragingEstimator11update_rateExx.maxtimers,_ZN4padl3ptp18AveragingEstimator7compareExx.maxtimers $M 0
	.globl	_ZN4padl3ptp18AveragingEstimator11update_rateExx.maxchanends
	.weak	_ZN4padl3ptp18AveragingEstimator11update_rateExx.maxchanends
	.set	_ZN4padl3ptp18AveragingEstimator11update_rateExx.maxchanends,_ZN4padl3ptp18AveragingEstimator7compareExx.maxchanends $M 0
	.globl	_ZN4padl3ptp18AveragingEstimator12update_delayEv.nstackwords
	.weak	_ZN4padl3ptp18AveragingEstimator12update_delayEv.nstackwords
	.set	_ZN4padl3ptp18AveragingEstimator12update_delayEv.nstackwords,((_ZN4padl3ptp18AveragingEstimator12median_delayEx.nstackwords) + 6)
	.globl	_ZN4padl3ptp18AveragingEstimator12update_delayEv.maxcores
	.weak	_ZN4padl3ptp18AveragingEstimator12update_delayEv.maxcores
	.set	_ZN4padl3ptp18AveragingEstimator12update_delayEv.maxcores,_ZN4padl3ptp18AveragingEstimator12median_delayEx.maxcores $M 1
	.globl	_ZN4padl3ptp18AveragingEstimator12update_delayEv.maxtimers
	.weak	_ZN4padl3ptp18AveragingEstimator12update_delayEv.maxtimers
	.set	_ZN4padl3ptp18AveragingEstimator12update_delayEv.maxtimers,_ZN4padl3ptp18AveragingEstimator12median_delayEx.maxtimers $M 0
	.globl	_ZN4padl3ptp18AveragingEstimator12update_delayEv.maxchanends
	.weak	_ZN4padl3ptp18AveragingEstimator12update_delayEv.maxchanends
	.set	_ZN4padl3ptp18AveragingEstimator12update_delayEv.maxchanends,_ZN4padl3ptp18AveragingEstimator12median_delayEx.maxchanends $M 0
	.globl	_ZN4padl3ptp18AveragingEstimator8move_mapExx.nstackwords
	.weak	_ZN4padl3ptp18AveragingEstimator8move_mapExx.nstackwords
	.set	_ZN4padl3ptp18AveragingEstimator8move_mapExx.nstackwords,2
	.globl	_ZN4padl3ptp18AveragingEstimator8move_mapExx.maxcores
	.weak	_ZN4padl3ptp18AveragingEstimator8move_mapExx.maxcores
	.set	_ZN4padl3ptp18AveragingEstimator8move_mapExx.maxcores,1
	.globl	_ZN4padl3ptp18AveragingEstimator8move_mapExx.maxtimers
	.weak	_ZN4padl3ptp18AveragingEstimator8move_mapExx.maxtimers
	.set	_ZN4padl3ptp18AveragingEstimator8move_mapExx.maxtimers,0
	.globl	_ZN4padl3ptp18AveragingEstimator8move_mapExx.maxchanends
	.weak	_ZN4padl3ptp18AveragingEstimator8move_mapExx.maxchanends
	.set	_ZN4padl3ptp18AveragingEstimator8move_mapExx.maxchanends,0
	.globl	_ZN4padl3ptp18AveragingEstimator7compareExx.nstackwords
	.weak	_ZN4padl3ptp18AveragingEstimator7compareExx.nstackwords
	.set	_ZN4padl3ptp18AveragingEstimator7compareExx.nstackwords,((_ZN4padl3ptp18AveragingEstimator12average_rateElx.nstackwords $M _ZN4padl3ptp18AveragingEstimator14count_unstableEv.nstackwords $M __divdi3.nstackwords) + 8)
	.globl	_ZN4padl3ptp18AveragingEstimator7compareExx.maxcores
	.weak	_ZN4padl3ptp18AveragingEstimator7compareExx.maxcores
	.set	_ZN4padl3ptp18AveragingEstimator7compareExx.maxcores,_ZN4padl3ptp18AveragingEstimator12average_rateElx.maxcores $M _ZN4padl3ptp18AveragingEstimator14count_unstableEv.maxcores $M __divdi3.maxcores $M 1
	.globl	_ZN4padl3ptp18AveragingEstimator7compareExx.maxtimers
	.weak	_ZN4padl3ptp18AveragingEstimator7compareExx.maxtimers
	.set	_ZN4padl3ptp18AveragingEstimator7compareExx.maxtimers,_ZN4padl3ptp18AveragingEstimator12average_rateElx.maxtimers $M _ZN4padl3ptp18AveragingEstimator14count_unstableEv.maxtimers $M __divdi3.maxtimers $M 0
	.globl	_ZN4padl3ptp18AveragingEstimator7compareExx.maxchanends
	.weak	_ZN4padl3ptp18AveragingEstimator7compareExx.maxchanends
	.set	_ZN4padl3ptp18AveragingEstimator7compareExx.maxchanends,_ZN4padl3ptp18AveragingEstimator12average_rateElx.maxchanends $M _ZN4padl3ptp18AveragingEstimator14count_unstableEv.maxchanends $M __divdi3.maxchanends $M 0
	.globl	_ZN4padl3ptp18AveragingEstimator14count_unstableEv.nstackwords
	.weak	_ZN4padl3ptp18AveragingEstimator14count_unstableEv.nstackwords
	.set	_ZN4padl3ptp18AveragingEstimator14count_unstableEv.nstackwords,((_ZN4padl3ptp18AveragingEstimator9lose_lockEv.nstackwords) + 2)
	.globl	_ZN4padl3ptp18AveragingEstimator14count_unstableEv.maxcores
	.weak	_ZN4padl3ptp18AveragingEstimator14count_unstableEv.maxcores
	.set	_ZN4padl3ptp18AveragingEstimator14count_unstableEv.maxcores,_ZN4padl3ptp18AveragingEstimator9lose_lockEv.maxcores $M 1
	.globl	_ZN4padl3ptp18AveragingEstimator14count_unstableEv.maxtimers
	.weak	_ZN4padl3ptp18AveragingEstimator14count_unstableEv.maxtimers
	.set	_ZN4padl3ptp18AveragingEstimator14count_unstableEv.maxtimers,_ZN4padl3ptp18AveragingEstimator9lose_lockEv.maxtimers $M 0
	.globl	_ZN4padl3ptp18AveragingEstimator14count_unstableEv.maxchanends
	.weak	_ZN4padl3ptp18AveragingEstimator14count_unstableEv.maxchanends
	.set	_ZN4padl3ptp18AveragingEstimator14count_unstableEv.maxchanends,_ZN4padl3ptp18AveragingEstimator9lose_lockEv.maxchanends $M 0
	.globl	_ZN4padl3ptp18AveragingEstimator12average_rateElx.nstackwords
	.weak	_ZN4padl3ptp18AveragingEstimator12average_rateElx.nstackwords
	.set	_ZN4padl3ptp18AveragingEstimator12average_rateElx.nstackwords,((_ZN4padl3ptp18AveragingEstimator12count_stableEx.nstackwords $M _ZN4padl3ptp18AveragingEstimator14count_unstableEv.nstackwords) + 6)
	.globl	_ZN4padl3ptp18AveragingEstimator12average_rateElx.maxcores
	.weak	_ZN4padl3ptp18AveragingEstimator12average_rateElx.maxcores
	.set	_ZN4padl3ptp18AveragingEstimator12average_rateElx.maxcores,_ZN4padl3ptp18AveragingEstimator12count_stableEx.maxcores $M _ZN4padl3ptp18AveragingEstimator14count_unstableEv.maxcores $M 1
	.globl	_ZN4padl3ptp18AveragingEstimator12average_rateElx.maxtimers
	.weak	_ZN4padl3ptp18AveragingEstimator12average_rateElx.maxtimers
	.set	_ZN4padl3ptp18AveragingEstimator12average_rateElx.maxtimers,_ZN4padl3ptp18AveragingEstimator12count_stableEx.maxtimers $M _ZN4padl3ptp18AveragingEstimator14count_unstableEv.maxtimers $M 0
	.globl	_ZN4padl3ptp18AveragingEstimator12average_rateElx.maxchanends
	.weak	_ZN4padl3ptp18AveragingEstimator12average_rateElx.maxchanends
	.set	_ZN4padl3ptp18AveragingEstimator12average_rateElx.maxchanends,_ZN4padl3ptp18AveragingEstimator12count_stableEx.maxchanends $M _ZN4padl3ptp18AveragingEstimator14count_unstableEv.maxchanends $M 0
	.globl	_ZN4padl3ptp18AveragingEstimator12count_stableEx.nstackwords
	.weak	_ZN4padl3ptp18AveragingEstimator12count_stableEx.nstackwords
	.set	_ZN4padl3ptp18AveragingEstimator12count_stableEx.nstackwords,6
	.globl	_ZN4padl3ptp18AveragingEstimator12count_stableEx.maxcores
	.weak	_ZN4padl3ptp18AveragingEstimator12count_stableEx.maxcores
	.set	_ZN4padl3ptp18AveragingEstimator12count_stableEx.maxcores,1
	.globl	_ZN4padl3ptp18AveragingEstimator12count_stableEx.maxtimers
	.weak	_ZN4padl3ptp18AveragingEstimator12count_stableEx.maxtimers
	.set	_ZN4padl3ptp18AveragingEstimator12count_stableEx.maxtimers,0
	.globl	_ZN4padl3ptp18AveragingEstimator12count_stableEx.maxchanends
	.weak	_ZN4padl3ptp18AveragingEstimator12count_stableEx.maxchanends
	.set	_ZN4padl3ptp18AveragingEstimator12count_stableEx.maxchanends,0
	.globl	_ZN4padl3ptp18AveragingEstimator8on_delayExx.nstackwords
	.weak	_ZN4padl3ptp18AveragingEstimator8on_delayExx.nstackwords
	.set	_ZN4padl3ptp18AveragingEstimator8on_delayExx.nstackwords,((_ZNK4padl3ptp7TimeMap2atEx.nstackwords) + 4)
	.globl	_ZN4padl3ptp18AveragingEstimator8on_delayExx.maxcores
	.weak	_ZN4padl3ptp18AveragingEstimator8on_delayExx.maxcores
	.set	_ZN4padl3ptp18AveragingEstimator8on_delayExx.maxcores,_ZNK4padl3ptp7TimeMap2atEx.maxcores $M 1
	.globl	_ZN4padl3ptp18AveragingEstimator8on_delayExx.maxtimers
	.weak	_ZN4padl3ptp18AveragingEstimator8on_delayExx.maxtimers
	.set	_ZN4padl3ptp18AveragingEstimator8on_delayExx.maxtimers,_ZNK4padl3ptp7TimeMap2atEx.maxtimers $M 0
	.globl	_ZN4padl3ptp18AveragingEstimator8on_delayExx.maxchanends
	.weak	_ZN4padl3ptp18AveragingEstimator8on_delayExx.maxchanends
	.set	_ZN4padl3ptp18AveragingEstimator8on_delayExx.maxchanends,_ZNK4padl3ptp7TimeMap2atEx.maxchanends $M 0
	.globl	_ZN4padl3ptp18AveragingEstimator12median_delayEx.nstackwords
	.weak	_ZN4padl3ptp18AveragingEstimator12median_delayEx.nstackwords
	.set	_ZN4padl3ptp18AveragingEstimator12median_delayEx.nstackwords,((__memcpy_4.nstackwords) + 16)
	.globl	_ZN4padl3ptp18AveragingEstimator12median_delayEx.maxcores
	.weak	_ZN4padl3ptp18AveragingEstimator12median_delayEx.maxcores
	.set	_ZN4padl3ptp18AveragingEstimator12median_delayEx.maxcores,__memcpy_4.maxcores $M 1
	.globl	_ZN4padl3ptp18AveragingEstimator12median_delayEx.maxtimers
	.weak	_ZN4padl3ptp18AveragingEstimator12median_delayEx.maxtimers
	.set	_ZN4padl3ptp18AveragingEstimator12median_delayEx.maxtimers,__memcpy_4.maxtimers $M 0
	.globl	_ZN4padl3ptp18AveragingEstimator12median_delayEx.maxchanends
	.weak	_ZN4padl3ptp18AveragingEstimator12median_delayEx.maxchanends
	.set	_ZN4padl3ptp18AveragingEstimator12median_delayEx.maxchanends,__memcpy_4.maxchanends $M 0
	.globl	_ZN4padl3ptp17EarliestEstimator13change_masterEv.nstackwords
	.weak	_ZN4padl3ptp17EarliestEstimator13change_masterEv.nstackwords
	.set	_ZN4padl3ptp17EarliestEstimator13change_masterEv.nstackwords,0
	.globl	_ZN4padl3ptp17EarliestEstimator13change_masterEv.maxcores
	.weak	_ZN4padl3ptp17EarliestEstimator13change_masterEv.maxcores
	.set	_ZN4padl3ptp17EarliestEstimator13change_masterEv.maxcores,1
	.globl	_ZN4padl3ptp17EarliestEstimator13change_masterEv.maxtimers
	.weak	_ZN4padl3ptp17EarliestEstimator13change_masterEv.maxtimers
	.set	_ZN4padl3ptp17EarliestEstimator13change_masterEv.maxtimers,0
	.globl	_ZN4padl3ptp17EarliestEstimator13change_masterEv.maxchanends
	.weak	_ZN4padl3ptp17EarliestEstimator13change_masterEv.maxchanends
	.set	_ZN4padl3ptp17EarliestEstimator13change_masterEv.maxchanends,0
	.globl	_ZN4padl3ptp17EarliestEstimator10drop_tripsEv.nstackwords
	.weak	_ZN4padl3ptp17EarliestEstimator10drop_tripsEv.nstackwords
	.set	_ZN4padl3ptp17EarliestEstimator10drop_tripsEv.nstackwords,0
	.globl	_ZN4padl3ptp17EarliestEstimator10drop_tripsEv.maxcores
	.weak	_ZN4padl3ptp17EarliestEstimator10drop_tripsEv.maxcores
	.set	_ZN4padl3ptp17EarliestEstimator10drop_tripsEv.maxcores,1
	.globl	_ZN4padl3ptp17EarliestEstimator10drop_tripsEv.maxtimers
	.weak	_ZN4padl3ptp17EarliestEstimator10drop_tripsEv.maxtimers
	.set	_ZN4padl3ptp17EarliestEstimator10drop_tripsEv.maxtimers,0
	.globl	_ZN4padl3ptp17EarliestEstimator10drop_tripsEv.maxchanends
	.weak	_ZN4padl3ptp17EarliestEstimator10drop_tripsEv.maxchanends
	.set	_ZN4padl3ptp17EarliestEstimator10drop_tripsEv.maxchanends,0
	.globl	_ZN4padl3ptp17EarliestEstimator9lose_lockEv.nstackwords
	.weak	_ZN4padl3ptp17EarliestEstimator9lose_lockEv.nstackwords
	.set	_ZN4padl3ptp17EarliestEstimator9lose_lockEv.nstackwords,((_ZN4padl3ptp17EarliestEstimator13change_masterEv.nstackwords) + 2)
	.globl	_ZN4padl3ptp17EarliestEstimator9lose_lockEv.maxcores
	.weak	_ZN4padl3ptp17EarliestEstimator9lose_lockEv.maxcores
	.set	_ZN4padl3ptp17EarliestEstimator9lose_lockEv.maxcores,_ZN4padl3ptp17EarliestEstimator13change_masterEv.maxcores $M 1
	.globl	_ZN4padl3ptp17EarliestEstimator9lose_lockEv.maxtimers
	.weak	_ZN4padl3ptp17EarliestEstimator9lose_lockEv.maxtimers
	.set	_ZN4padl3ptp17EarliestEstimator9lose_lockEv.maxtimers,_ZN4padl3ptp17EarliestEstimator13change_masterEv.maxtimers $M 0
	.globl	_ZN4padl3ptp17EarliestEstimator9lose_lockEv.maxchanends
	.weak	_ZN4padl3ptp17EarliestEstimator9lose_lockEv.maxchanends
	.set	_ZN4padl3ptp17EarliestEstimator9lose_lockEv.maxchanends,_ZN4padl3ptp17EarliestEstimator13change_masterEv.maxchanends $M 0
	.globl	_ZN4padl3ptp17EarliestEstimator9keep_rateEv.nstackwords
	.weak	_ZN4padl3ptp17EarliestEstimator9keep_rateEv.nstackwords
	.set	_ZN4padl3ptp17EarliestEstimator9keep_rateEv.nstackwords,0
	.globl	_ZN4padl3ptp17EarliestEstimator9keep_rateEv.maxcores
	.weak	_ZN4padl3ptp17EarliestEstimator9keep_rateEv.maxcores
	.set	_ZN4padl3ptp17EarliestEstimator9keep_rateEv.maxcores,1
	.globl	_ZN4padl3ptp17EarliestEstimator9keep_rateEv.maxtimers
	.weak	_ZN4padl3ptp17EarliestEstimator9keep_rateEv.maxtimers
	.set	_ZN4padl3ptp17EarliestEstimator9keep_rateEv.maxtimers,0
	.globl	_ZN4padl3ptp17EarliestEstimator9keep_rateEv.maxchanends
	.weak	_ZN4padl3ptp17EarliestEstimator9keep_rateEv.maxchanends
	.set	_ZN4padl3ptp17EarliestEstimator9keep_rateEv.maxchanends,0
	.globl	_ZNK4padl3ptp17EarliestEstimator3mapEv.nstackwords
	.weak	_ZNK4padl3ptp17EarliestEstimator3mapEv.nstackwords
	.set	_ZNK4padl3ptp17EarliestEstimator3mapEv.nstackwords,2
	.globl	_ZNK4padl3ptp17EarliestEstimator3mapEv.maxcores
	.weak	_ZNK4padl3ptp17EarliestEstimator3mapEv.maxcores
	.set	_ZNK4padl3ptp17EarliestEstimator3mapEv.maxcores,1
	.globl	_ZNK4padl3ptp17EarliestEstimator3mapEv.maxtimers
	.weak	_ZNK4padl3ptp17EarliestEstimator3mapEv.maxtimers
	.set	_ZNK4padl3ptp17EarliestEstimator3mapEv.maxtimers,0
	.globl	_ZNK4padl3ptp17EarliestEstimator3mapEv.maxchanends
	.weak	_ZNK4padl3ptp17EarliestEstimator3mapEv.maxchanends
	.set	_ZNK4padl3ptp17EarliestEstimator3mapEv.maxchanends,0
	.globl	_ZN4padl3ptp17EarliestEstimator5beginExx.nstackwords
	.weak	_ZN4padl3ptp17EarliestEstimator5beginExx.nstackwords
	.set	_ZN4padl3ptp17EarliestEstimator5beginExx.nstackwords,6
	.globl	_ZN4padl3ptp17EarliestEstimator5beginExx.maxcores
	.weak	_ZN4padl3ptp17EarliestEstimator5beginExx.maxcores
	.set	_ZN4padl3ptp17EarliestEstimator5beginExx.maxcores,1
	.globl	_ZN4padl3ptp17EarliestEstimator5beginExx.maxtimers
	.weak	_ZN4padl3ptp17EarliestEstimator5beginExx.maxtimers
	.set	_ZN4padl3ptp17EarliestEstimator5beginExx.maxtimers,0
	.globl	_ZN4padl3ptp17EarliestEstimator5beginExx.maxchanends
	.weak	_ZN4padl3ptp17EarliestEstimator5beginExx.maxchanends
	.set	_ZN4padl3ptp17EarliestEstimator5beginExx.maxchanends,0
	.globl	_ZN4padl3ptp17EarliestEstimator11open_windowEx.nstackwords
	.weak	_ZN4padl3ptp17EarliestEstimator11open_windowEx.nstackwords
	.set	_ZN4padl3ptp17EarliestEstimator11open_windowEx.nstackwords,0
	.globl	_ZN4padl3ptp17EarliestEstimator11open_windowEx.maxcores
	.weak	_ZN4padl3ptp17EarliestEstimator11open_windowEx.maxcores
	.set	_ZN4padl3ptp17EarliestEstimator11open_windowEx.maxcores,1
	.globl	_ZN4padl3ptp17EarliestEstimator11open_windowEx.maxtimers
	.weak	_ZN4padl3ptp17EarliestEstimator11open_windowEx.maxtimers
	.set	_ZN4padl3ptp17EarliestEstimator11open_windowEx.maxtimers,0
	.globl	_ZN4padl3ptp17EarliestEstimator11open_windowEx.maxchanends
	.weak	_ZN4padl3ptp17EarliestEstimator11open_windowEx.maxchanends
	.set	_ZN4padl3ptp17EarliestEstimator11open_windowEx.maxchanends,0
	.globl	_ZN4padl3ptp17EarliestEstimator7on_syncExx.nstackwords
	.weak	_ZN4padl3ptp17EarliestEstimator7on_syncExx.nstackwords
	.set	_ZN4padl3ptp17EarliestEstimator7on_syncExx.nstackwords,((_ZN4padl3ptp17EarliestEstimator10end_windowEx.nstackwords $M _ZN4padl3ptp17EarliestEstimator5beginExx.nstackwords $M _ZNK4padl3ptp7TimeMap2atEx.nstackwords) + 10)
	.globl	_ZN4padl3ptp17EarliestEstimator7on_syncExx.maxcores
	.weak	_ZN4padl3ptp17EarliestEstimator7on_syncExx.maxcores
	.set	_ZN4padl3ptp17EarliestEstimator7on_syncExx.maxcores,_ZN4padl3ptp17EarliestEstimator10end_windowEx.maxcores $M _ZN4padl3ptp17EarliestEstimator5beginExx.maxcores $M _ZNK4padl3ptp7TimeMap2atEx.maxcores $M 1
	.globl	_ZN4padl3ptp17EarliestEstimator7on_syncExx.maxtimers
	.weak	_ZN4padl3ptp17EarliestEstimator7on_syncExx.maxtimers
	.set	_ZN4padl3ptp17EarliestEstimator7on_syncExx.maxtimers,_ZN4padl3ptp17EarliestEstimator10end_windowEx.maxtimers $M _ZN4padl3ptp17EarliestEstimator5beginExx.maxtimers $M _ZNK4padl3ptp7TimeMap2atEx.maxtimers $M 0
	.globl	_ZN4padl3ptp17EarliestEstimator7on_syncExx.maxchanends
	.weak	_ZN4padl3ptp17EarliestEstimator7on_syncExx.maxchanends
	.set	_ZN4padl3ptp17EarliestEstimator7on_syncExx.maxchanends,_ZN4padl3ptp17EarliestEstimator10end_windowEx.maxchanends $M _ZN4padl3ptp17EarliestEstimator5beginExx.maxchanends $M _ZNK4padl3ptp7TimeMap2atEx.maxchanends $M 0
	.globl	_ZN4padl3ptp17EarliestEstimator10end_windowEx.nstackwords
	.weak	_ZN4padl3ptp17EarliestEstimator10end_windowEx.nstackwords
	.set	_ZN4padl3ptp17EarliestEstimator10end_windowEx.nstackwords,((_ZN4padl3ptp17EarliestEstimator5countEx.nstackwords $M _ZN4padl3ptp17EarliestEstimator6followExx.nstackwords $M _ZN4padl3ptp17EarliestEstimator9lose_lockEv.nstackwords) + 10)
	.globl	_ZN4padl3ptp17EarliestEstimator10end_windowEx.maxcores
	.weak	_ZN4padl3ptp17EarliestEstimator10end_windowEx.maxcores
	.set	_ZN4padl3ptp17EarliestEstimator10end_windowEx.maxcores,_ZN4padl3ptp17EarliestEstimator5countEx.maxcores $M _ZN4padl3ptp17EarliestEstimator6followExx.maxcores $M _ZN4padl3ptp17EarliestEstimator9lose_lockEv.maxcores $M 1
	.globl	_ZN4padl3ptp17EarliestEstimator10end_windowEx.maxtimers
	.weak	_ZN4padl3ptp17EarliestEstimator10end_windowEx.maxtimers
	.set	_ZN4padl3ptp17EarliestEstimator10end_windowEx.maxtimers,_ZN4padl3ptp17EarliestEstimator5countEx.maxtimers $M _ZN4padl3ptp17EarliestEstimator6followExx.maxtimers $M _ZN4padl3ptp17EarliestEstimator9lose_lockEv.maxtimers $M 0
	.globl	_ZN4padl3ptp17EarliestEstimator10end_windowEx.maxchanends
	.weak	_ZN4padl3ptp17EarliestEstimator10end_windowEx.maxchanends
	.set	_ZN4padl3ptp17EarliestEstimator10end_windowEx.maxchanends,_ZN4padl3ptp17EarliestEstimator5countEx.maxchanends $M _ZN4padl3ptp17EarliestEstimator6followExx.maxchanends $M _ZN4padl3ptp17EarliestEstimator9lose_lockEv.maxchanends $M 0
	.globl	_ZNK4padl3ptp17EarliestEstimator10is_settledEv.nstackwords
	.weak	_ZNK4padl3ptp17EarliestEstimator10is_settledEv.nstackwords
	.set	_ZNK4padl3ptp17EarliestEstimator10is_settledEv.nstackwords,0
	.globl	_ZNK4padl3ptp17EarliestEstimator10is_settledEv.maxcores
	.weak	_ZNK4padl3ptp17EarliestEstimator10is_settledEv.maxcores
	.set	_ZNK4padl3ptp17EarliestEstimator10is_settledEv.maxcores,1
	.globl	_ZNK4padl3ptp17EarliestEstimator10is_settledEv.maxtimers
	.weak	_ZNK4padl3ptp17EarliestEstimator10is_settledEv.maxtimers
	.set	_ZNK4padl3ptp17EarliestEstimator10is_settledEv.maxtimers,0
	.globl	_ZNK4padl3ptp17EarliestEstimator10is_settledEv.maxchanends
	.weak	_ZNK4padl3ptp17EarliestEstimator10is_settledEv.maxchanends
	.set	_ZNK4padl3ptp17EarliestEstimator10is_settledEv.maxchanends,0
	.globl	_ZN4padl3ptp17EarliestEstimator5countEx.nstackwords
	.weak	_ZN4padl3ptp17EarliestEstimator5countEx.nstackwords
	.set	_ZN4padl3ptp17EarliestEstimator5countEx.nstackwords,2
	.globl	_ZN4padl3ptp17EarliestEstimator5countEx.maxcores
	.weak	_ZN4padl3ptp17EarliestEstimator5countEx.maxcores
	.set	_ZN4padl3ptp17EarliestEstimator5countEx.maxcores,1
	.globl	_ZN4padl3ptp17EarliestEstimator5countEx.maxtimers
	.weak	_ZN4padl3ptp17EarliestEstimator5countEx.maxtimers
	.set	_ZN4padl3ptp17EarliestEstimator5countEx.maxtimers,0
	.globl	_ZN4padl3ptp17EarliestEstimator5countEx.maxchanends
	.weak	_ZN4padl3ptp17EarliestEstimator5countEx.maxchanends
	.set	_ZN4padl3ptp17EarliestEstimator5countEx.maxchanends,0
	.globl	_ZNK4padl3ptp17EarliestEstimator7is_stepEx.nstackwords
	.weak	_ZNK4padl3ptp17EarliestEstimator7is_stepEx.nstackwords
	.set	_ZNK4padl3ptp17EarliestEstimator7is_stepEx.nstackwords,2
	.globl	_ZNK4padl3ptp17EarliestEstimator7is_stepEx.maxcores
	.weak	_ZNK4padl3ptp17EarliestEstimator7is_stepEx.maxcores
	.set	_ZNK4padl3ptp17EarliestEstimator7is_stepEx.maxcores,1
	.globl	_ZNK4padl3ptp17EarliestEstimator7is_stepEx.maxtimers
	.weak	_ZNK4padl3ptp17EarliestEstimator7is_stepEx.maxtimers
	.set	_ZNK4padl3ptp17EarliestEstimator7is_stepEx.maxtimers,0
	.globl	_ZNK4padl3ptp17EarliestEstimator7is_stepEx.maxchanends
	.weak	_ZNK4padl3ptp17EarliestEstimator7is_stepEx.maxchanends
	.set	_ZNK4padl3ptp17EarliestEstimator7is_stepEx.maxchanends,0
	.globl	_ZN4padl3ptp17EarliestEstimator7is_lateEx.nstackwords
	.weak	_ZN4padl3ptp17EarliestEstimator7is_lateEx.nstackwords
	.set	_ZN4padl3ptp17EarliestEstimator7is_lateEx.nstackwords,0
	.globl	_ZN4padl3ptp17EarliestEstimator7is_lateEx.maxcores
	.weak	_ZN4padl3ptp17EarliestEstimator7is_lateEx.maxcores
	.set	_ZN4padl3ptp17EarliestEstimator7is_lateEx.maxcores,1
	.globl	_ZN4padl3ptp17EarliestEstimator7is_lateEx.maxtimers
	.weak	_ZN4padl3ptp17EarliestEstimator7is_lateEx.maxtimers
	.set	_ZN4padl3ptp17EarliestEstimator7is_lateEx.maxtimers,0
	.globl	_ZN4padl3ptp17EarliestEstimator7is_lateEx.maxchanends
	.weak	_ZN4padl3ptp17EarliestEstimator7is_lateEx.maxchanends
	.set	_ZN4padl3ptp17EarliestEstimator7is_lateEx.maxchanends,0
	.globl	_ZN4padl3ptp17EarliestEstimator6followExx.nstackwords
	.weak	_ZN4padl3ptp17EarliestEstimator6followExx.nstackwords
	.set	_ZN4padl3ptp17EarliestEstimator6followExx.nstackwords,((_ZN4padl3ptp17EarliestEstimator5steerExx.nstackwords $M _ZN4padl3ptp17EarliestEstimator9use_tripsEv.nstackwords $M _ZNK4padl3ptp17EarliestEstimator10is_settledEv.nstackwords) + 8)
	.globl	_ZN4padl3ptp17EarliestEstimator6followExx.maxcores
	.weak	_ZN4padl3ptp17EarliestEstimator6followExx.maxcores
	.set	_ZN4padl3ptp17EarliestEstimator6followExx.maxcores,_ZN4padl3ptp17EarliestEstimator5steerExx.maxcores $M _ZN4padl3ptp17EarliestEstimator9use_tripsEv.maxcores $M _ZNK4padl3ptp17EarliestEstimator10is_settledEv.maxcores $M 1
	.globl	_ZN4padl3ptp17EarliestEstimator6followExx.maxtimers
	.weak	_ZN4padl3ptp17EarliestEstimator6followExx.maxtimers
	.set	_ZN4padl3ptp17EarliestEstimator6followExx.maxtimers,_ZN4padl3ptp17EarliestEstimator5steerExx.maxtimers $M _ZN4padl3ptp17EarliestEstimator9use_tripsEv.maxtimers $M _ZNK4padl3ptp17EarliestEstimator10is_settledEv.maxtimers $M 0
	.globl	_ZN4padl3ptp17EarliestEstimator6followExx.maxchanends
	.weak	_ZN4padl3ptp17EarliestEstimator6followExx.maxchanends
	.set	_ZN4padl3ptp17EarliestEstimator6followExx.maxchanends,_ZN4padl3ptp17EarliestEstimator5steerExx.maxchanends $M _ZN4padl3ptp17EarliestEstimator9use_tripsEv.maxchanends $M _ZNK4padl3ptp17EarliestEstimator10is_settledEv.maxchanends $M 0
	.globl	_ZN4padl3ptp17EarliestEstimator9use_tripsEv.nstackwords
	.weak	_ZN4padl3ptp17EarliestEstimator9use_tripsEv.nstackwords
	.set	_ZN4padl3ptp17EarliestEstimator9use_tripsEv.nstackwords,((_ZN4padl3ptp17EarliestEstimator8add_tripEl.nstackwords) + 4)
	.globl	_ZN4padl3ptp17EarliestEstimator9use_tripsEv.maxcores
	.weak	_ZN4padl3ptp17EarliestEstimator9use_tripsEv.maxcores
	.set	_ZN4padl3ptp17EarliestEstimator9use_tripsEv.maxcores,_ZN4padl3ptp17EarliestEstimator8add_tripEl.maxcores $M 1
	.globl	_ZN4padl3ptp17EarliestEstimator9use_tripsEv.maxtimers
	.weak	_ZN4padl3ptp17EarliestEstimator9use_tripsEv.maxtimers
	.set	_ZN4padl3ptp17EarliestEstimator9use_tripsEv.maxtimers,_ZN4padl3ptp17EarliestEstimator8add_tripEl.maxtimers $M 0
	.globl	_ZN4padl3ptp17EarliestEstimator9use_tripsEv.maxchanends
	.weak	_ZN4padl3ptp17EarliestEstimator9use_tripsEv.maxchanends
	.set	_ZN4padl3ptp17EarliestEstimator9use_tripsEv.maxchanends,_ZN4padl3ptp17EarliestEstimator8add_tripEl.maxchanends $M 0
	.globl	_ZN4padl3ptp17EarliestEstimator5steerExx.nstackwords
	.weak	_ZN4padl3ptp17EarliestEstimator5steerExx.nstackwords
	.set	_ZN4padl3ptp17EarliestEstimator5steerExx.nstackwords,((_ZNK4padl3ptp7TimeMap2atEx.nstackwords $M __divdi3.nstackwords) + 14)
	.globl	_ZN4padl3ptp17EarliestEstimator5steerExx.maxcores
	.weak	_ZN4padl3ptp17EarliestEstimator5steerExx.maxcores
	.set	_ZN4padl3ptp17EarliestEstimator5steerExx.maxcores,_ZNK4padl3ptp7TimeMap2atEx.maxcores $M __divdi3.maxcores $M 1
	.globl	_ZN4padl3ptp17EarliestEstimator5steerExx.maxtimers
	.weak	_ZN4padl3ptp17EarliestEstimator5steerExx.maxtimers
	.set	_ZN4padl3ptp17EarliestEstimator5steerExx.maxtimers,_ZNK4padl3ptp7TimeMap2atEx.maxtimers $M __divdi3.maxtimers $M 0
	.globl	_ZN4padl3ptp17EarliestEstimator5steerExx.maxchanends
	.weak	_ZN4padl3ptp17EarliestEstimator5steerExx.maxchanends
	.set	_ZN4padl3ptp17EarliestEstimator5steerExx.maxchanends,_ZNK4padl3ptp7TimeMap2atEx.maxchanends $M __divdi3.maxchanends $M 0
	.globl	_ZN4padl3ptp17EarliestEstimator8on_delayExx.nstackwords
	.weak	_ZN4padl3ptp17EarliestEstimator8on_delayExx.nstackwords
	.set	_ZN4padl3ptp17EarliestEstimator8on_delayExx.nstackwords,((_ZNK4padl3ptp7TimeMap2atEx.nstackwords) + 4)
	.globl	_ZN4padl3ptp17EarliestEstimator8on_delayExx.maxcores
	.weak	_ZN4padl3ptp17EarliestEstimator8on_delayExx.maxcores
	.set	_ZN4padl3ptp17EarliestEstimator8on_delayExx.maxcores,_ZNK4padl3ptp7TimeMap2atEx.maxcores $M 1
	.globl	_ZN4padl3ptp17EarliestEstimator8on_delayExx.maxtimers
	.weak	_ZN4padl3ptp17EarliestEstimator8on_delayExx.maxtimers
	.set	_ZN4padl3ptp17EarliestEstimator8on_delayExx.maxtimers,_ZNK4padl3ptp7TimeMap2atEx.maxtimers $M 0
	.globl	_ZN4padl3ptp17EarliestEstimator8on_delayExx.maxchanends
	.weak	_ZN4padl3ptp17EarliestEstimator8on_delayExx.maxchanends
	.set	_ZN4padl3ptp17EarliestEstimator8on_delayExx.maxchanends,_ZNK4padl3ptp7TimeMap2atEx.maxchanends $M 0
	.globl	_ZN4padl3ptp17EarliestEstimator8add_tripEl.nstackwords
	.weak	_ZN4padl3ptp17EarliestEstimator8add_tripEl.nstackwords
	.set	_ZN4padl3ptp17EarliestEstimator8add_tripEl.nstackwords,2
	.globl	_ZN4padl3ptp17EarliestEstimator8add_tripEl.maxcores
	.weak	_ZN4padl3ptp17EarliestEstimator8add_tripEl.maxcores
	.set	_ZN4padl3ptp17EarliestEstimator8add_tripEl.maxcores,1
	.globl	_ZN4padl3ptp17EarliestEstimator8add_tripEl.maxtimers
	.weak	_ZN4padl3ptp17EarliestEstimator8add_tripEl.maxtimers
	.set	_ZN4padl3ptp17EarliestEstimator8add_tripEl.maxtimers,0
	.globl	_ZN4padl3ptp17EarliestEstimator8add_tripEl.maxchanends
	.weak	_ZN4padl3ptp17EarliestEstimator8add_tripEl.maxchanends
	.set	_ZN4padl3ptp17EarliestEstimator8add_tripEl.maxchanends,0
	.globl	_ZNK4padl3ptp7TimeMap6gainedEx.nstackwords
	.weak	_ZNK4padl3ptp7TimeMap6gainedEx.nstackwords
	.set	_ZNK4padl3ptp7TimeMap6gainedEx.nstackwords,4
	.globl	_ZNK4padl3ptp7TimeMap6gainedEx.maxcores
	.weak	_ZNK4padl3ptp7TimeMap6gainedEx.maxcores
	.set	_ZNK4padl3ptp7TimeMap6gainedEx.maxcores,1
	.globl	_ZNK4padl3ptp7TimeMap6gainedEx.maxtimers
	.weak	_ZNK4padl3ptp7TimeMap6gainedEx.maxtimers
	.set	_ZNK4padl3ptp7TimeMap6gainedEx.maxtimers,0
	.globl	_ZNK4padl3ptp7TimeMap6gainedEx.maxchanends
	.weak	_ZNK4padl3ptp7TimeMap6gainedEx.maxchanends
	.set	_ZNK4padl3ptp7TimeMap6gainedEx.maxchanends,0
