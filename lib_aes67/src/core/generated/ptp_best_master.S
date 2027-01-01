	.issue_mode single
	.file	"ptp_best_master.cpp"
	.text
	.globl	_ZN4padl3ptp10MasterRank4fromERKNS0_15AnnounceMessageE
	.p2align	1
	.type	_ZN4padl3ptp10MasterRank4fromERKNS0_15AnnounceMessageE,@function
	.cc_top _ZN4padl3ptp10MasterRank4fromERKNS0_15AnnounceMessageE.function,_ZN4padl3ptp10MasterRank4fromERKNS0_15AnnounceMessageE
	.p2align 2
_ZN4padl3ptp10MasterRank4fromERKNS0_15AnnounceMessageE:
	ENTSP_lu6 8
	stw r4, sp[6]
	stw r5, sp[5]
	stw r6, sp[4]
	stw r7, sp[3]
	stw r8, sp[2]
	stw r9, sp[1]
	mov r4, r1
	mov r5, r0
	ldc r0, 47
	ld8u r0, r4[r0]
	ldc r7, 0
	st8 r0, r5[r7]
	ldc r0, 48
	ld8u r0, r4[r0]
	mkmsk r8, 1
	st8 r0, r5[r8]
	ldc r0, 49
	ld8u r0, r4[r0]
	ldc r1, 2
	st8 r0, r5[r1]
	add r0, r5, 4
	ldc r1, 50
	add r2, r4, r1
	ld8u r1, r4[r1]
	ld8u r2, r2[r8]
	shl r2, r2, 8
	or r1, r2, r1
	byterev r1, r1
	shr r1, r1, 16
	st16 r1, r0[r7]
	ldc r0, 52
	ld8u r0, r4[r0]
	ldc r1, 6
	st8 r0, r5[r1]
	add r0, r5, 7
	ldc r1, 53
	add r1, r4, r1
	ldc r2, 8
	bl memmove
	ldaw r0, r5[4]
	ldc r1, 61
	add r2, r4, r1
	ld8u r1, r4[r1]
	ld8u r2, r2[r8]
	shl r2, r2, 8
	or r1, r2, r1
	byterev r1, r1
	shr r1, r1, 16
	st16 r1, r0[r7]
	ldc r0, 18
	add r9, r5, r0
	ldaw r0, r4[5]
	bl __misaligned_load
	mov r6, r0
	ldaw r0, r4[6]
	bl __misaligned_load
	ldc r1, 22
	add r1, r5, r1
	st16 r0, r1[r7]
	st16 r6, r9[r7]
	add r1, r9, 6
	shr r0, r0, 16
	st16 r0, r1[r7]
	ldaw r0, r5[5]
	shr r1, r6, 16
	st16 r1, r0[r7]
	ldc r0, 26
	add r0, r5, r0
	ldaw r1, r4[7]
	ldc r2, 28
	ld8u r2, r4[r2]
	ld8u r1, r1[r8]
	shl r1, r1, 8
	or r1, r1, r2
	byterev r1, r1
	shr r1, r1, 16
	st16 r1, r0[r7]
	ldw r9, sp[1]
	ldw r8, sp[2]
	ldw r7, sp[3]
	ldw r6, sp[4]
	ldw r5, sp[5]
	ldw r4, sp[6]
	retsp 8
	.cc_bottom _ZN4padl3ptp10MasterRank4fromERKNS0_15AnnounceMessageE.function
.Lfunc_end0:
	.size	_ZN4padl3ptp10MasterRank4fromERKNS0_15AnnounceMessageE, .Lfunc_end0-_ZN4padl3ptp10MasterRank4fromERKNS0_15AnnounceMessageE

	.section	.cp.rodata.cst4,"aMc",@progbits,4
	.p2align	2
.LCPI1_0:
	.long	4294967289
.LCPI1_1:
	.long	1000000000
	.text
	.globl	_ZN4padl3ptp11interval_nsEaa
	.p2align	1
	.type	_ZN4padl3ptp11interval_nsEaa,@function
	.cc_top _ZN4padl3ptp11interval_nsEaa.function,_ZN4padl3ptp11interval_nsEaa
	.p2align 2
_ZN4padl3ptp11interval_nsEaa:
	ENTSP_lu6 2
	mov r3, r1
	mov r2, r0
	ldw r0, cp[.LCPI1_0]
	lss r11, r2, r0
	ldc r1, 0
	ldw r0, cp[.LCPI1_1]
	bt r11, .LBB1_5
	lss r3, r3, r2
	bt r3, .LBB1_5
	ashr r0, r2, 32
	bt r0, .LBB1_3
	ldw r0, cp[.LCPI1_1]
	bl __ashldi3
.LBB1_5:
	retsp 2
.LBB1_3:
	neg r2, r2
	ldw r0, cp[.LCPI1_1]
	bl __lshrdi3
	retsp 2
	.cc_bottom _ZN4padl3ptp11interval_nsEaa.function
.Lfunc_end1:
	.size	_ZN4padl3ptp11interval_nsEaa, .Lfunc_end1-_ZN4padl3ptp11interval_nsEaa

	.globl	_ZN4padl3ptp9Candidate4fromERKNS0_15AnnounceMessageEx
	.p2align	1
	.type	_ZN4padl3ptp9Candidate4fromERKNS0_15AnnounceMessageEx,@function
	.cc_top _ZN4padl3ptp9Candidate4fromERKNS0_15AnnounceMessageEx.function,_ZN4padl3ptp9Candidate4fromERKNS0_15AnnounceMessageEx
	.p2align 2
_ZN4padl3ptp9Candidate4fromERKNS0_15AnnounceMessageEx:
	ENTSP_lu6 6
	stw r4, sp[4]
	stw r5, sp[3]
	stw r6, sp[2]
	stw r7, sp[1]
	mov r7, r3
	mov r6, r2
	mov r5, r1
	mov r4, r0
	bl _ZN4padl3ptp10MasterRank4fromERKNS0_15AnnounceMessageE
	ldaw r0, r4[7]
	ldc r1, 30
	add r2, r5, r1
	ld8u r3, r5[r1]
	mkmsk r11, 1
	ld8u r2, r2[r11]
	shl r2, r2, 8
	or r2, r2, r3
	byterev r2, r2
	shr r2, r2, 16
	ldc r3, 0
	st16 r2, r0[r3]
	st8 r11, r4[r1]
	mkmsk r0, 3
	ld8u r0, r5[r0]
	shr r0, r0, 3
	zext r0, 1
	mkmsk r1, 5
	st8 r0, r4[r1]
	stw r7, r4[9]
	stw r6, r4[8]
	ldc r0, 33
	ld8u r0, r5[r0]
	sext r0, 8
	ldc r1, 4
	bl _ZN4padl3ptp11interval_nsEaa
	stw r1, r4[11]
	stw r0, r4[10]
	ldw r7, sp[1]
	ldw r6, sp[2]
	ldw r5, sp[3]
	ldw r4, sp[4]
	retsp 6
	.cc_bottom _ZN4padl3ptp9Candidate4fromERKNS0_15AnnounceMessageEx.function
.Lfunc_end2:
	.size	_ZN4padl3ptp9Candidate4fromERKNS0_15AnnounceMessageEx, .Lfunc_end2-_ZN4padl3ptp9Candidate4fromERKNS0_15AnnounceMessageEx

	.globl	_ZNK4padl3ptp9Candidate7is_fromERKNS0_12PortIdentityE
	.p2align	1
	.type	_ZNK4padl3ptp9Candidate7is_fromERKNS0_12PortIdentityE,@function
	.cc_top _ZNK4padl3ptp9Candidate7is_fromERKNS0_12PortIdentityE.function,_ZNK4padl3ptp9Candidate7is_fromERKNS0_12PortIdentityE
	.p2align 2
_ZNK4padl3ptp9Candidate7is_fromERKNS0_12PortIdentityE:
	ENTSP_lu6 8
	stw r4, sp[6]
	stw r5, sp[5]
	stw r6, sp[4]
	stw r7, sp[3]
	stw r8, sp[2]
	stw r9, sp[1]
	mov r4, r1
	mov r5, r0
	ldc r0, 30
	ld8u r0, r5[r0]
	bf r0, .LBB3_1
	ldc r0, 18
	add r0, r5, r0
	ldc r1, 22
	add r1, r5, r1
	ldc r6, 0
	ld16s r1, r1[r6]
	zext r1, 16
	add r2, r0, 6
	ld16s r2, r2[r6]
	shl r2, r2, 16
	or r8, r1, r2
	ldaw r1, r5[5]
	ld16s r1, r1[r6]
	shl r1, r1, 16
	ld16s r0, r0[r6]
	zext r0, 16
	or r9, r0, r1
	add r0, r4, 4
	bl __misaligned_load
	mov r7, r0
	mov r0, r4
	bl __misaligned_load
	xor r0, r9, r0
	xor r1, r8, r7
	or r0, r0, r1
	bt r0, .LBB3_4
	ldc r0, 26
	add r0, r5, r0
	ldc r1, 0
	ld16s r0, r0[r1]
	zext r0, 16
	ldc r1, 8
	ld8u r1, r4[r1]
	ldc r2, 9
	ld8u r2, r4[r2]
	shl r2, r2, 8
	or r1, r2, r1
	byterev r1, r1
	shr r1, r1, 16
	eq r6, r0, r1
	bu .LBB3_4
.LBB3_1:
	ldc r6, 0
.LBB3_4:
	mov r0, r6
	ldw r9, sp[1]
	ldw r8, sp[2]
	ldw r7, sp[3]
	ldw r6, sp[4]
	ldw r5, sp[5]
	ldw r4, sp[6]
	retsp 8
	.cc_bottom _ZNK4padl3ptp9Candidate7is_fromERKNS0_12PortIdentityE.function
.Lfunc_end3:
	.size	_ZNK4padl3ptp9Candidate7is_fromERKNS0_12PortIdentityE, .Lfunc_end3-_ZNK4padl3ptp9Candidate7is_fromERKNS0_12PortIdentityE

	.globl	_ZNK4padl3ptp9Candidate9is_recentExi
	.p2align	1
	.type	_ZNK4padl3ptp9Candidate9is_recentExi,@function
	.cc_top _ZNK4padl3ptp9Candidate9is_recentExi.function,_ZNK4padl3ptp9Candidate9is_recentExi
	.p2align 2
_ZNK4padl3ptp9Candidate9is_recentExi:
	ENTSP_lu6 0
	extsp 4
	stw r4, sp[2]
	stw r5, sp[1]
	stw r6, sp[0]
	ldw r11, r0[9]
	ldw r4, r0[8]
	ldc r5, 0
	lsub r4, r1, r1, r4, r5
	lsub r11, r2, r2, r11, r4
	ashr r11, r3, 32
	ldw r4, r0[11]
	ldw r6, r0[10]
	lmul r5, r0, r6, r3, r5, r5
	mul r11, r6, r11
	lmul r11, r3, r4, r3, r5, r11
	eq r11, r2, r3
	bt r11, .LBB4_1
	lss r0, r2, r3
	bu .LBB4_3
.LBB4_1:
	lsu r0, r1, r0
.LBB4_3:
	ldw r6, sp[0]
	ldw r5, sp[1]
	ldw r4, sp[2]
	ldaw sp, sp[4]
	retsp 0
	.cc_bottom _ZNK4padl3ptp9Candidate9is_recentExi.function
.Lfunc_end4:
	.size	_ZNK4padl3ptp9Candidate9is_recentExi, .Lfunc_end4-_ZNK4padl3ptp9Candidate9is_recentExi

	.section	.cp.rodata.cst4,"aMc",@progbits,4
	.p2align	2
.LCPI5_0:
	.long	4294967248
	.text
	.globl	_ZN4padl3ptp14CandidateTable4findERKNS0_12PortIdentityE
	.p2align	1
	.type	_ZN4padl3ptp14CandidateTable4findERKNS0_12PortIdentityE,@function
	.cc_top _ZN4padl3ptp14CandidateTable4findERKNS0_12PortIdentityE.function,_ZN4padl3ptp14CandidateTable4findERKNS0_12PortIdentityE
	.p2align 2
_ZN4padl3ptp14CandidateTable4findERKNS0_12PortIdentityE:
	ENTSP_lu6 8
	stw r4, sp[6]
	stw r5, sp[5]
	stw r6, sp[4]
	stw r7, sp[3]
	stw r8, sp[2]
	stw r9, sp[1]
	mov r6, r1
	mov r5, r0
	ldc r4, 0
	ldc r7, 240
	ldc r9, 48
	mov r8, r4
.LBB5_1:
	eq r0, r8, r7
	bt r0, .LBB5_4
	add r0, r5, r8
	mov r1, r6
	bl _ZNK4padl3ptp9Candidate7is_fromERKNS0_12PortIdentityE
	add r8, r8, r9
	bf r0, .LBB5_1
	add r0, r5, r8
	ldw r1, cp[.LCPI5_0]
	add r4, r0, r1
.LBB5_4:
	mov r0, r4
	ldw r9, sp[1]
	ldw r8, sp[2]
	ldw r7, sp[3]
	ldw r6, sp[4]
	ldw r5, sp[5]
	ldw r4, sp[6]
	retsp 8
	.cc_bottom _ZN4padl3ptp14CandidateTable4findERKNS0_12PortIdentityE.function
.Lfunc_end5:
	.size	_ZN4padl3ptp14CandidateTable4findERKNS0_12PortIdentityE, .Lfunc_end5-_ZN4padl3ptp14CandidateTable4findERKNS0_12PortIdentityE

	.globl	_ZN4padl3ptp14CandidateTable10make_placeERKNS0_10MasterRankEx
	.p2align	1
	.type	_ZN4padl3ptp14CandidateTable10make_placeERKNS0_10MasterRankEx,@function
	.cc_top _ZN4padl3ptp14CandidateTable10make_placeERKNS0_10MasterRankEx.function,_ZN4padl3ptp14CandidateTable10make_placeERKNS0_10MasterRankEx
	.p2align 2
_ZN4padl3ptp14CandidateTable10make_placeERKNS0_10MasterRankEx:
	ENTSP_lu6 12
	stw r4, sp[11]
	stw r5, sp[10]
	stw r6, sp[9]
	stw r7, sp[8]
	stw r8, sp[7]
	stw r9, sp[6]
	stw r10, sp[5]
	mov r6, r3
	mov r8, r2
	mov r4, r1
	mov r5, r0
	ldc r9, 0
	stw r9, sp[4]
	ldaw r0, dp[_ZNSt3__16ranges5__cpo4findE]
	ldaw r2, sp[4]
	ldc r7, 30
	mov r1, r5
	mov r3, r7
	bl _ZNKSt3__16ranges6__findclB8nn200100ITkNS0_11input_rangeERNS_5arrayIN4padl3ptp9CandidateELj5EEEiMS6_hQ25indirect_binary_predicateINS0_8equal_toENS_16__projected_implIDTclL_ZNS0_5__cpo5beginEEclsr3stdE7declvalIRT_EEEET1_E6__typeEPKT0_EEENS_7_IfImplIX14borrowed_rangeISD_EEE7_SelectISF_NS0_8danglingEEEOSD_RSK_SG_
	ldc r1, 240
	add r2, r5, r1
	eq r2, r0, r2
	bf r2, .LBB6_10
	ldc r3, 48
	mov r11, r9
	stw r5, sp[1]
.LBB6_2:
	eq r0, r11, r1
	bt r0, .LBB6_9
	add r0, r5, r11
	ld8u r2, r0[r7]
	eq r2, r2, 1
	bf r2, .LBB6_8
	mov r5, r7
	mov r7, r4
	ldw r2, r0[9]
	ldw r4, r0[8]
	mov r3, r8
	mov r1, r9
	lsub r4, r10, r8, r4, r9
	mov r8, r6
	lsub r2, r4, r6, r2, r4
	ldw r9, r0[11]
	ldw r2, r0[10]
	mkmsk r6, 5
	shr r6, r2, r6
	shl r9, r9, 1
	or r9, r9, r6
	eq r6, r4, r9
	bt r6, .LBB6_5
	lss r2, r4, r9
	bu .LBB6_7
.LBB6_5:
	shl r2, r2, 1
	lsu r2, r10, r2
.LBB6_7:
	eq r2, r2, 0
	mov r4, r7
	mov r6, r8
	mov r8, r3
	mov r9, r1
	mov r7, r5
	ldw r5, sp[1]
	ldc r1, 240
	ldc r3, 48
	bt r2, .LBB6_10
.LBB6_8:
	add r11, r11, r3
	bu .LBB6_2
.LBB6_9:
	ldaw r0, dp[_ZNSt3__16ranges5__cpo11max_elementE]
	ldaw r2, sp[3]
	ldc r6, 0
	mov r1, r5
	mov r3, r6
	bl _ZNKSt3__16ranges13__max_elementclB8nn200100ITkNS0_13forward_rangeERNS_5arrayIN4padl3ptp9CandidateELj5EEEMS6_NS5_10MasterRankETkNS_26indirect_strict_weak_orderINS_16__projected_implIDTclL_ZNS0_5__cpo5beginEEclsr3stdE7declvalIRT_EEEET0_E6__typeEEENS0_4lessEEENS_7_IfImplIX14borrowed_rangeISE_EEE7_SelectISG_NS0_8danglingEEEOSE_T1_SH_
	mov r5, r0
	ldaw r7, sp[2]
	mov r0, r7
	mov r1, r4
	mov r2, r5
	bl _ZNK4padl3ptp10MasterRankssERKS1_
	ld8u r0, r7[r6]
	shl r0, r0, 24
	ashr r0, r0, 32
	and r0, r0, r5
.LBB6_10:
	ldw r10, sp[5]
	ldw r9, sp[6]
	ldw r8, sp[7]
	ldw r7, sp[8]
	ldw r6, sp[9]
	ldw r5, sp[10]
	ldw r4, sp[11]
	retsp 12
	.cc_bottom _ZN4padl3ptp14CandidateTable10make_placeERKNS0_10MasterRankEx.function
.Lfunc_end6:
	.size	_ZN4padl3ptp14CandidateTable10make_placeERKNS0_10MasterRankEx, .Lfunc_end6-_ZN4padl3ptp14CandidateTable10make_placeERKNS0_10MasterRankEx

	.weak	_ZNKSt3__16ranges6__findclB8nn200100ITkNS0_11input_rangeERNS_5arrayIN4padl3ptp9CandidateELj5EEEiMS6_hQ25indirect_binary_predicateINS0_8equal_toENS_16__projected_implIDTclL_ZNS0_5__cpo5beginEEclsr3stdE7declvalIRT_EEEET1_E6__typeEPKT0_EEENS_7_IfImplIX14borrowed_rangeISD_EEE7_SelectISF_NS0_8danglingEEEOSD_RSK_SG_
	.p2align	1
	.type	_ZNKSt3__16ranges6__findclB8nn200100ITkNS0_11input_rangeERNS_5arrayIN4padl3ptp9CandidateELj5EEEiMS6_hQ25indirect_binary_predicateINS0_8equal_toENS_16__projected_implIDTclL_ZNS0_5__cpo5beginEEclsr3stdE7declvalIRT_EEEET1_E6__typeEPKT0_EEENS_7_IfImplIX14borrowed_rangeISD_EEE7_SelectISF_NS0_8danglingEEEOSD_RSK_SG_,@function
	.cc_top _ZNKSt3__16ranges6__findclB8nn200100ITkNS0_11input_rangeERNS_5arrayIN4padl3ptp9CandidateELj5EEEiMS6_hQ25indirect_binary_predicateINS0_8equal_toENS_16__projected_implIDTclL_ZNS0_5__cpo5beginEEclsr3stdE7declvalIRT_EEEET1_E6__typeEPKT0_EEENS_7_IfImplIX14borrowed_rangeISD_EEE7_SelectISF_NS0_8danglingEEEOSD_RSK_SG_.function,_ZNKSt3__16ranges6__findclB8nn200100ITkNS0_11input_rangeERNS_5arrayIN4padl3ptp9CandidateELj5EEEiMS6_hQ25indirect_binary_predicateINS0_8equal_toENS_16__projected_implIDTclL_ZNS0_5__cpo5beginEEclsr3stdE7declvalIRT_EEEET1_E6__typeEPKT0_EEENS_7_IfImplIX14borrowed_rangeISD_EEE7_SelectISF_NS0_8danglingEEEOSD_RSK_SG_
	.p2align 2
_ZNKSt3__16ranges6__findclB8nn200100ITkNS0_11input_rangeERNS_5arrayIN4padl3ptp9CandidateELj5EEEiMS6_hQ25indirect_binary_predicateINS0_8equal_toENS_16__projected_implIDTclL_ZNS0_5__cpo5beginEEclsr3stdE7declvalIRT_EEEET1_E6__typeEPKT0_EEENS_7_IfImplIX14borrowed_rangeISD_EEE7_SelectISF_NS0_8danglingEEEOSD_RSK_SG_:
	ENTSP_lu6 2
	mov r0, r1
	stw r3, sp[1]
	ldc r1, 240
	add r1, r0, r1
	ldaw r3, sp[1]
	bl _ZNSt3__16ranges6__find13__find_unwrapB8nn200100IPN4padl3ptp9CandidateES6_iMS5_hEET_S8_T0_RKT1_RT2_
	retsp 2
	.cc_bottom _ZNKSt3__16ranges6__findclB8nn200100ITkNS0_11input_rangeERNS_5arrayIN4padl3ptp9CandidateELj5EEEiMS6_hQ25indirect_binary_predicateINS0_8equal_toENS_16__projected_implIDTclL_ZNS0_5__cpo5beginEEclsr3stdE7declvalIRT_EEEET1_E6__typeEPKT0_EEENS_7_IfImplIX14borrowed_rangeISD_EEE7_SelectISF_NS0_8danglingEEEOSD_RSK_SG_.function
.Lfunc_end7:
	.size	_ZNKSt3__16ranges6__findclB8nn200100ITkNS0_11input_rangeERNS_5arrayIN4padl3ptp9CandidateELj5EEEiMS6_hQ25indirect_binary_predicateINS0_8equal_toENS_16__projected_implIDTclL_ZNS0_5__cpo5beginEEclsr3stdE7declvalIRT_EEEET1_E6__typeEPKT0_EEENS_7_IfImplIX14borrowed_rangeISD_EEE7_SelectISF_NS0_8danglingEEEOSD_RSK_SG_, .Lfunc_end7-_ZNKSt3__16ranges6__findclB8nn200100ITkNS0_11input_rangeERNS_5arrayIN4padl3ptp9CandidateELj5EEEiMS6_hQ25indirect_binary_predicateINS0_8equal_toENS_16__projected_implIDTclL_ZNS0_5__cpo5beginEEclsr3stdE7declvalIRT_EEEET1_E6__typeEPKT0_EEENS_7_IfImplIX14borrowed_rangeISD_EEE7_SelectISF_NS0_8danglingEEEOSD_RSK_SG_

	.weak	_ZNKSt3__16ranges13__max_elementclB8nn200100ITkNS0_13forward_rangeERNS_5arrayIN4padl3ptp9CandidateELj5EEEMS6_NS5_10MasterRankETkNS_26indirect_strict_weak_orderINS_16__projected_implIDTclL_ZNS0_5__cpo5beginEEclsr3stdE7declvalIRT_EEEET0_E6__typeEEENS0_4lessEEENS_7_IfImplIX14borrowed_rangeISE_EEE7_SelectISG_NS0_8danglingEEEOSE_T1_SH_
	.p2align	1
	.type	_ZNKSt3__16ranges13__max_elementclB8nn200100ITkNS0_13forward_rangeERNS_5arrayIN4padl3ptp9CandidateELj5EEEMS6_NS5_10MasterRankETkNS_26indirect_strict_weak_orderINS_16__projected_implIDTclL_ZNS0_5__cpo5beginEEclsr3stdE7declvalIRT_EEEET0_E6__typeEEENS0_4lessEEENS_7_IfImplIX14borrowed_rangeISE_EEE7_SelectISG_NS0_8danglingEEEOSE_T1_SH_,@function
	.cc_top _ZNKSt3__16ranges13__max_elementclB8nn200100ITkNS0_13forward_rangeERNS_5arrayIN4padl3ptp9CandidateELj5EEEMS6_NS5_10MasterRankETkNS_26indirect_strict_weak_orderINS_16__projected_implIDTclL_ZNS0_5__cpo5beginEEclsr3stdE7declvalIRT_EEEET0_E6__typeEEENS0_4lessEEENS_7_IfImplIX14borrowed_rangeISE_EEE7_SelectISG_NS0_8danglingEEEOSE_T1_SH_.function,_ZNKSt3__16ranges13__max_elementclB8nn200100ITkNS0_13forward_rangeERNS_5arrayIN4padl3ptp9CandidateELj5EEEMS6_NS5_10MasterRankETkNS_26indirect_strict_weak_orderINS_16__projected_implIDTclL_ZNS0_5__cpo5beginEEclsr3stdE7declvalIRT_EEEET0_E6__typeEEENS0_4lessEEENS_7_IfImplIX14borrowed_rangeISE_EEE7_SelectISG_NS0_8danglingEEEOSE_T1_SH_
	.p2align 2
_ZNKSt3__16ranges13__max_elementclB8nn200100ITkNS0_13forward_rangeERNS_5arrayIN4padl3ptp9CandidateELj5EEEMS6_NS5_10MasterRankETkNS_26indirect_strict_weak_orderINS_16__projected_implIDTclL_ZNS0_5__cpo5beginEEclsr3stdE7declvalIRT_EEEET0_E6__typeEEENS0_4lessEEENS_7_IfImplIX14borrowed_rangeISE_EEE7_SelectISG_NS0_8danglingEEEOSE_T1_SH_:
	ENTSP_lu6 4
	mov r0, r1
	ldc r1, 0
	ld8u r2, r2[r1]
	ldaw r11, sp[1]
	st8 r2, r11[r1]
	stw r3, sp[3]
	stw r11, sp[2]
	ldc r1, 240
	add r1, r0, r1
	ldaw r2, sp[2]
	ldaw r3, sp[3]
	bl _ZNSt3__16ranges18__min_element_implB8nn200100IPN4padl3ptp9CandidateES5_MS4_NS3_10MasterRankEZNKS0_13__max_elementclB8nn200100ITkNS0_13forward_rangeERNS_5arrayIS4_Lj5EEES7_TkNS_26indirect_strict_weak_orderINS_16__projected_implIDTclL_ZNS0_5__cpo5beginEEclsr3stdE7declvalIRT_EEEET0_E6__typeEEENS0_4lessEEENS_7_IfImplIX14borrowed_rangeISG_EEE7_SelectISI_NS0_8danglingEEEOSG_T1_SJ_EUlSS_OSJ_E_EESG_SG_SJ_RT2_RST_
	retsp 4
	.cc_bottom _ZNKSt3__16ranges13__max_elementclB8nn200100ITkNS0_13forward_rangeERNS_5arrayIN4padl3ptp9CandidateELj5EEEMS6_NS5_10MasterRankETkNS_26indirect_strict_weak_orderINS_16__projected_implIDTclL_ZNS0_5__cpo5beginEEclsr3stdE7declvalIRT_EEEET0_E6__typeEEENS0_4lessEEENS_7_IfImplIX14borrowed_rangeISE_EEE7_SelectISG_NS0_8danglingEEEOSE_T1_SH_.function
.Lfunc_end8:
	.size	_ZNKSt3__16ranges13__max_elementclB8nn200100ITkNS0_13forward_rangeERNS_5arrayIN4padl3ptp9CandidateELj5EEEMS6_NS5_10MasterRankETkNS_26indirect_strict_weak_orderINS_16__projected_implIDTclL_ZNS0_5__cpo5beginEEclsr3stdE7declvalIRT_EEEET0_E6__typeEEENS0_4lessEEENS_7_IfImplIX14borrowed_rangeISE_EEE7_SelectISG_NS0_8danglingEEEOSE_T1_SH_, .Lfunc_end8-_ZNKSt3__16ranges13__max_elementclB8nn200100ITkNS0_13forward_rangeERNS_5arrayIN4padl3ptp9CandidateELj5EEEMS6_NS5_10MasterRankETkNS_26indirect_strict_weak_orderINS_16__projected_implIDTclL_ZNS0_5__cpo5beginEEclsr3stdE7declvalIRT_EEEET0_E6__typeEEENS0_4lessEEENS_7_IfImplIX14borrowed_rangeISE_EEE7_SelectISG_NS0_8danglingEEEOSE_T1_SH_

	.weak	_ZNK4padl3ptp10MasterRankssERKS1_
	.p2align	1
	.type	_ZNK4padl3ptp10MasterRankssERKS1_,@function
	.cc_top _ZNK4padl3ptp10MasterRankssERKS1_.function,_ZNK4padl3ptp10MasterRankssERKS1_
	.p2align 2
_ZNK4padl3ptp10MasterRankssERKS1_:
	ENTSP_lu6 8
	stw r4, sp[7]
	stw r5, sp[6]
	stw r6, sp[5]
	stw r7, sp[4]
	stw r8, sp[3]
	stw r9, sp[2]
	stw r10, sp[1]
	mov r5, r2
	mov r6, r1
	mov r4, r0
	ldc r10, 0
	ld8u r0, r6[r10]
	ld8u r1, r5[r10]
	eq r2, r0, r1
	bf r2, .LBB9_1
	mkmsk r1, 1
	ld8u r0, r6[r1]
	ld8u r1, r5[r1]
	eq r2, r0, r1
	bf r2, .LBB9_1
	ldc r1, 2
	ld8u r0, r6[r1]
	ld8u r1, r5[r1]
	eq r2, r0, r1
	bf r2, .LBB9_1
	add r0, r6, 4
	ld16s r0, r0[r10]
	zext r0, 16
	add r1, r5, 4
	ld16s r1, r1[r10]
	zext r1, 16
	eq r2, r0, r1
	bf r2, .LBB9_1
	ldc r1, 6
	ld8u r0, r6[r1]
	ld8u r1, r5[r1]
	eq r2, r0, r1
	bf r2, .LBB9_1
	add r0, r6, 7
	add r9, r5, 7
	bl __misaligned_load
	mov r7, r0
	add r0, r6, 11
	bl __misaligned_load
	mov r8, r0
	mov r0, r9
	bl __misaligned_load
	mov r9, r0
	add r0, r5, 11
	bl __misaligned_load
	xor r1, r8, r0
	xor r2, r7, r9
	or r1, r2, r1
	bt r1, .LBB9_7
	ldaw r0, r6[4]
	ld16s r0, r0[r10]
	zext r0, 16
	ldaw r1, r5[4]
	ld16s r1, r1[r10]
	zext r1, 16
	eq r2, r0, r1
	bf r2, .LBB9_1
	ldc r0, 18
	add r2, r6, r0
	add r1, r5, r0
	ldc r3, 22
	add r0, r6, r3
	ld16s r0, r0[r10]
	zext r0, 16
	add r11, r2, 6
	ld16s r11, r11[r10]
	shl r11, r11, 16
	or r0, r0, r11
	ldaw r11, r6[5]
	ld16s r11, r11[r10]
	shl r11, r11, 16
	ld16s r2, r2[r10]
	zext r2, 16
	or r2, r2, r11
	add r3, r5, r3
	ld16s r3, r3[r10]
	zext r3, 16
	add r11, r1, 6
	ld16s r11, r11[r10]
	shl r11, r11, 16
	or r3, r3, r11
	ldaw r11, r5[5]
	ld16s r11, r11[r10]
	shl r11, r11, 16
	ld16s r1, r1[r10]
	zext r1, 16
	or r11, r1, r11
	xor r1, r2, r11
	xor r7, r0, r3
	or r1, r1, r7
	bt r1, .LBB9_16
	ldc r0, 26
	add r1, r6, r0
	ld16s r1, r1[r10]
	zext r1, 16
	add r0, r5, r0
	ld16s r0, r0[r10]
	zext r0, 16
	lsu r2, r1, r0
	lsu r0, r0, r1
	bu .LBB9_24
.LBB9_1:
	lsu r2, r0, r1
	lsu r0, r1, r0
.LBB9_24:
	sub r0, r0, r2
.LBB9_25:
	st8 r0, r4[r10]
	ldw r10, sp[1]
	ldw r9, sp[2]
	ldw r8, sp[3]
	ldw r7, sp[4]
	ldw r6, sp[5]
	ldw r5, sp[6]
	ldw r4, sp[7]
	retsp 8
.LBB9_7:
	byterev r0, r0
	byterev r2, r9
	byterev r3, r8
	byterev r11, r7
	eq r5, r11, r2
	bt r5, .LBB9_8
	lsu r1, r11, r2
	bu .LBB9_10
.LBB9_8:
	lsu r1, r3, r0
.LBB9_10:
	bt r5, .LBB9_11
	lsu r0, r2, r11
	bu .LBB9_13
.LBB9_11:
	lsu r0, r0, r3
.LBB9_13:
	sub r0, r0, r1
	bu .LBB9_25
.LBB9_16:
	byterev r1, r3
	byterev r3, r11
	byterev r11, r0
	byterev r2, r2
	eq r5, r2, r3
	bt r5, .LBB9_17
	lsu r0, r2, r3
	bu .LBB9_19
.LBB9_17:
	lsu r0, r11, r1
.LBB9_19:
	bt r5, .LBB9_20
	lsu r1, r3, r2
	bu .LBB9_22
.LBB9_20:
	lsu r1, r1, r11
.LBB9_22:
	sub r0, r1, r0
	bu .LBB9_25
	.cc_bottom _ZNK4padl3ptp10MasterRankssERKS1_.function
.Lfunc_end9:
	.size	_ZNK4padl3ptp10MasterRankssERKS1_, .Lfunc_end9-_ZNK4padl3ptp10MasterRankssERKS1_

	.globl	_ZN4padl3ptp14CandidateTable4noteERKNS0_15AnnounceMessageEx
	.p2align	1
	.type	_ZN4padl3ptp14CandidateTable4noteERKNS0_15AnnounceMessageEx,@function
	.cc_top _ZN4padl3ptp14CandidateTable4noteERKNS0_15AnnounceMessageEx.function,_ZN4padl3ptp14CandidateTable4noteERKNS0_15AnnounceMessageEx
	.p2align 2
_ZN4padl3ptp14CandidateTable4noteERKNS0_15AnnounceMessageEx:
	ENTSP_lu6 18
	stw r4, sp[17]
	stw r5, sp[16]
	stw r6, sp[15]
	stw r7, sp[14]
	stw r8, sp[13]
	mov r4, r3
	mov r5, r2
	mov r8, r1
	mov r6, r0
	ldaw r7, sp[1]
	mov r0, r7
	bl _ZN4padl3ptp9Candidate4fromERKNS0_15AnnounceMessageEx
	ldaw r1, r8[5]
	mov r0, r6
	bl _ZN4padl3ptp14CandidateTable4findERKNS0_12PortIdentityE
	bf r0, .LBB10_3
	ldc r1, 30
	ldc r2, 2
	st8 r2, r7[r1]
	ldaw r1, r0[7]
	ldc r4, 0
	ld16s r1, r1[r4]
	zext r1, 16
	ldaw r2, sp[8]
	ld16s r2, r2[r4]
	zext r2, 16
	eq r1, r1, r2
	bt r1, .LBB10_5
	mov r4, r0
	bu .LBB10_4
.LBB10_3:
	ldaw r1, sp[1]
	mov r0, r6
	mov r2, r5
	mov r3, r4
	bl _ZN4padl3ptp14CandidateTable10make_placeERKNS0_10MasterRankEx
	ldc r4, 0
	bf r0, .LBB10_5
.LBB10_4:
	ldaw r1, sp[1]
	ldc r2, 48
	bl __memcpy_4
.LBB10_5:
	mov r0, r4
	ldw r8, sp[13]
	ldw r7, sp[14]
	ldw r6, sp[15]
	ldw r5, sp[16]
	ldw r4, sp[17]
	retsp 18
	.cc_bottom _ZN4padl3ptp14CandidateTable4noteERKNS0_15AnnounceMessageEx.function
.Lfunc_end10:
	.size	_ZN4padl3ptp14CandidateTable4noteERKNS0_15AnnounceMessageEx, .Lfunc_end10-_ZN4padl3ptp14CandidateTable4noteERKNS0_15AnnounceMessageEx

	.section	.cp.rodata.cst4,"aMc",@progbits,4
	.p2align	2
.LCPI11_0:
	.long	1000000000
	.text
	.globl	_ZN4padl3ptp14CandidateTable6removeERKNS0_12PortIdentityE
	.p2align	1
	.type	_ZN4padl3ptp14CandidateTable6removeERKNS0_12PortIdentityE,@function
	.cc_top _ZN4padl3ptp14CandidateTable6removeERKNS0_12PortIdentityE.function,_ZN4padl3ptp14CandidateTable6removeERKNS0_12PortIdentityE
	.p2align 2
_ZN4padl3ptp14CandidateTable6removeERKNS0_12PortIdentityE:
	ENTSP_lu6 4
	stw r4, sp[3]
	stw r5, sp[2]
	stw r6, sp[1]
	bl _ZN4padl3ptp14CandidateTable4findERKNS0_12PortIdentityE
	mov r4, r0
	bf r4, .LBB11_2
	ldc r5, 0
	st16 r5, r4[r5]
	ldc r0, 2
	st8 r5, r4[r0]
	add r0, r4, 4
	st16 r5, r0[r5]
	ldc r0, 6
	st8 r5, r4[r0]
	add r6, r4, 7
	add r0, r4, 11
	mov r1, r5
	bl __misaligned_store
	mov r0, r6
	mov r1, r5
	bl __misaligned_store
	ldaw r0, r4[4]
	ldc r2, 24
	mov r1, r5
	bl memset
	stw r5, r4[11]
	ldw r0, cp[.LCPI11_0]
	stw r0, r4[10]
.LBB11_2:
	ldw r6, sp[1]
	ldw r5, sp[2]
	ldw r4, sp[3]
	retsp 4
	.cc_bottom _ZN4padl3ptp14CandidateTable6removeERKNS0_12PortIdentityE.function
.Lfunc_end11:
	.size	_ZN4padl3ptp14CandidateTable6removeERKNS0_12PortIdentityE, .Lfunc_end11-_ZN4padl3ptp14CandidateTable6removeERKNS0_12PortIdentityE

	.section	.cp.rodata.cst4,"aMc",@progbits,4
	.p2align	2
.LCPI12_0:
	.long	1000000000
	.text
	.globl	_ZN4padl3ptp14CandidateTable6expireEx
	.p2align	1
	.type	_ZN4padl3ptp14CandidateTable6expireEx,@function
	.cc_top _ZN4padl3ptp14CandidateTable6expireEx.function,_ZN4padl3ptp14CandidateTable6expireEx
	.p2align 2
_ZN4padl3ptp14CandidateTable6expireEx:
	ENTSP_lu6 10
	stw r4, sp[8]
	stw r5, sp[7]
	stw r6, sp[6]
	stw r7, sp[5]
	stw r8, sp[4]
	stw r9, sp[3]
	stw r10, sp[2]
	mov r9, r2
	mov r5, r1
	mov r6, r0
	ldc r10, 0
	ldc r8, 240
	mov r7, r10
	stw r6, sp[1]
.LBB12_1:
	eq r0, r7, r8
	bt r0, .LBB12_9
	add r4, r6, r7
	ldc r0, 30
	ld8u r0, r4[r0]
	bf r0, .LBB12_8
	ldw r1, r4[9]
	ldw r0, r4[8]
	lsub r2, r0, r5, r0, r10
	lsub r2, r1, r9, r1, r2
	ldw r3, r4[11]
	ldw r2, r4[10]
	ldc r11, 30
	shr r11, r2, r11
	shl r3, r3, 2
	or r3, r3, r11
	eq r11, r1, r3
	bt r11, .LBB12_4
	lss r0, r1, r3
	bf r0, .LBB12_7
	bu .LBB12_8
.LBB12_4:
	shl r1, r2, 2
	lsu r0, r0, r1
	bt r0, .LBB12_8
.LBB12_7:
	st16 r10, r4[r10]
	ldc r0, 2
	st8 r10, r4[r0]
	add r0, r4, 4
	st16 r10, r0[r10]
	ldc r0, 6
	st8 r10, r4[r0]
	mov r6, r8
	mov r8, r5
	mov r5, r9
	add r9, r4, 7
	add r0, r4, 11
	mov r1, r10
	bl __misaligned_store
	mov r0, r9
	mov r9, r5
	mov r5, r8
	mov r8, r6
	ldw r6, sp[1]
	mov r1, r10
	bl __misaligned_store
	ldaw r0, r4[4]
	mov r1, r10
	ldc r2, 24
	bl memset
	stw r10, r4[11]
	ldw r0, cp[.LCPI12_0]
	stw r0, r4[10]
.LBB12_8:
	ldc r0, 48
	add r7, r7, r0
	bu .LBB12_1
.LBB12_9:
	ldw r10, sp[2]
	ldw r9, sp[3]
	ldw r8, sp[4]
	ldw r7, sp[5]
	ldw r6, sp[6]
	ldw r5, sp[7]
	ldw r4, sp[8]
	retsp 10
	.cc_bottom _ZN4padl3ptp14CandidateTable6expireEx.function
.Lfunc_end12:
	.size	_ZN4padl3ptp14CandidateTable6expireEx, .Lfunc_end12-_ZN4padl3ptp14CandidateTable6expireEx

	.section	.cp.rodata.cst4,"aMc",@progbits,4
	.p2align	2
.LCPI13_0:
	.long	4294967056
	.text
	.globl	_ZNK4padl3ptp14CandidateTable14longest_windowEv
	.p2align	1
	.type	_ZNK4padl3ptp14CandidateTable14longest_windowEv,@function
	.cc_top _ZNK4padl3ptp14CandidateTable14longest_windowEv.function,_ZNK4padl3ptp14CandidateTable14longest_windowEv
	.p2align 2
_ZNK4padl3ptp14CandidateTable14longest_windowEv:
	ENTSP_lu6 0
	extsp 6
	stw r4, sp[5]
	stw r5, sp[4]
	stw r6, sp[3]
	stw r7, sp[2]
	stw r8, sp[1]
	stw r9, sp[0]
	ldc r2, 0
	ldw r3, cp[.LCPI13_0]
	ldc r11, 270
	ldc r4, 48
	ldc r5, 280
	ldc r6, 30
	mov r1, r2
	bf r3, .LBB13_11
.LBB13_2:
	add r7, r0, r3
	ld8u r8, r7[r11]
	bf r8, .LBB13_10
	add r7, r7, r5
	ldw r8, r7[1]
	ldw r7, r7[0]
	shr r9, r7, r6
	shl r8, r8, 2
	or r8, r8, r9
	shl r7, r7, 2
	eq r9, r1, r8
	bt r9, .LBB13_4
	lss r9, r8, r1
	bf r9, .LBB13_7
	bu .LBB13_8
.LBB13_4:
	lsu r9, r7, r2
	bt r9, .LBB13_8
.LBB13_7:
	mov r1, r8
.LBB13_8:
	bt r9, .LBB13_10
	mov r2, r7
.LBB13_10:
	add r3, r3, r4
	bt r3, .LBB13_2
.LBB13_11:
	mov r0, r2
	ldw r9, sp[0]
	ldw r8, sp[1]
	ldw r7, sp[2]
	ldw r6, sp[3]
	ldw r5, sp[4]
	ldw r4, sp[5]
	ldaw sp, sp[6]
	retsp 0
	.cc_bottom _ZNK4padl3ptp14CandidateTable14longest_windowEv.function
.Lfunc_end13:
	.size	_ZNK4padl3ptp14CandidateTable14longest_windowEv, .Lfunc_end13-_ZNK4padl3ptp14CandidateTable14longest_windowEv

	.globl	_ZNK4padl3ptp14CandidateTable4bestEx
	.p2align	1
	.type	_ZNK4padl3ptp14CandidateTable4bestEx,@function
	.cc_top _ZNK4padl3ptp14CandidateTable4bestEx.function,_ZNK4padl3ptp14CandidateTable4bestEx
	.p2align 2
_ZNK4padl3ptp14CandidateTable4bestEx:
	ENTSP_lu6 12
	stw r4, sp[10]
	stw r5, sp[9]
	stw r6, sp[8]
	stw r7, sp[7]
	stw r8, sp[6]
	stw r9, sp[5]
	stw r10, sp[4]
	mov r6, r0
	ldc r9, 0
	ldc r4, 240
	ldc r7, 30
	mov r10, r9
	stw r9, sp[2]
	stw r1, sp[1]
.LBB14_1:
	eq r0, r10, r4
	bt r0, .LBB14_11
	add r0, r6, r10
	ld8u r3, r0[r7]
	eq r3, r3, 2
	bf r3, .LBB14_10
	ldw r11, r0[9]
	ldw r3, r0[8]
	lsub r3, r5, r1, r3, r9
	lsub r3, r8, r2, r11, r3
	ldw r3, r0[11]
	ldw r0, r0[10]
	mkmsk r11, 2
	lmul r11, r0, r0, r11, r9, r9
	lda16 r3, r3[r3]
	add r3, r11, r3
	eq r11, r8, r3
	bt r11, .LBB14_4
	lss r0, r8, r3
	bu .LBB14_6
.LBB14_4:
	lsu r0, r5, r0
.LBB14_6:
	eq r0, r0, 0
	bt r0, .LBB14_10
	add r8, r6, r10
	ldw r0, sp[2]
	bf r0, .LBB14_9
	mov r5, r2
	mov r4, r7
	mov r7, r9
	ldaw r9, sp[3]
	mov r0, r9
	mov r1, r8
	ldw r2, sp[2]
	bl _ZNK4padl3ptp10MasterRankssERKS1_
	ld8u r0, r9[r7]
	mov r9, r7
	mov r7, r4
	mov r2, r5
	ldw r1, sp[1]
	ldc r4, 240
	sext r0, 8
	ashr r0, r0, 32
	bf r0, .LBB14_10
.LBB14_9:
	stw r8, sp[2]
.LBB14_10:
	ldc r0, 48
	add r10, r10, r0
	bu .LBB14_1
.LBB14_11:
	ldw r0, sp[2]
	ldw r10, sp[4]
	ldw r9, sp[5]
	ldw r8, sp[6]
	ldw r7, sp[7]
	ldw r6, sp[8]
	ldw r5, sp[9]
	ldw r4, sp[10]
	retsp 12
	.cc_bottom _ZNK4padl3ptp14CandidateTable4bestEx.function
.Lfunc_end14:
	.size	_ZNK4padl3ptp14CandidateTable4bestEx, .Lfunc_end14-_ZNK4padl3ptp14CandidateTable4bestEx

	.weak	_ZNSt3__16ranges6__find13__find_unwrapB8nn200100IPN4padl3ptp9CandidateES6_iMS5_hEET_S8_T0_RKT1_RT2_
	.p2align	1
	.type	_ZNSt3__16ranges6__find13__find_unwrapB8nn200100IPN4padl3ptp9CandidateES6_iMS5_hEET_S8_T0_RKT1_RT2_,@function
	.cc_top _ZNSt3__16ranges6__find13__find_unwrapB8nn200100IPN4padl3ptp9CandidateES6_iMS5_hEET_S8_T0_RKT1_RT2_.function,_ZNSt3__16ranges6__find13__find_unwrapB8nn200100IPN4padl3ptp9CandidateES6_iMS5_hEET_S8_T0_RKT1_RT2_
	.p2align 2
_ZNSt3__16ranges6__find13__find_unwrapB8nn200100IPN4padl3ptp9CandidateES6_iMS5_hEET_S8_T0_RKT1_RT2_:
	ENTSP_lu6 2
	bl _ZNSt3__16__findB8nn200100IPN4padl3ptp9CandidateES4_iMS3_hEET_S6_T0_RKT1_RT2_
	retsp 2
	.cc_bottom _ZNSt3__16ranges6__find13__find_unwrapB8nn200100IPN4padl3ptp9CandidateES6_iMS5_hEET_S8_T0_RKT1_RT2_.function
.Lfunc_end15:
	.size	_ZNSt3__16ranges6__find13__find_unwrapB8nn200100IPN4padl3ptp9CandidateES6_iMS5_hEET_S8_T0_RKT1_RT2_, .Lfunc_end15-_ZNSt3__16ranges6__find13__find_unwrapB8nn200100IPN4padl3ptp9CandidateES6_iMS5_hEET_S8_T0_RKT1_RT2_

	.weak	_ZNSt3__16__findB8nn200100IPN4padl3ptp9CandidateES4_iMS3_hEET_S6_T0_RKT1_RT2_
	.p2align	1
	.type	_ZNSt3__16__findB8nn200100IPN4padl3ptp9CandidateES4_iMS3_hEET_S6_T0_RKT1_RT2_,@function
	.cc_top _ZNSt3__16__findB8nn200100IPN4padl3ptp9CandidateES4_iMS3_hEET_S6_T0_RKT1_RT2_.function,_ZNSt3__16__findB8nn200100IPN4padl3ptp9CandidateES4_iMS3_hEET_S6_T0_RKT1_RT2_
	.p2align 2
_ZNSt3__16__findB8nn200100IPN4padl3ptp9CandidateES4_iMS3_hEET_S6_T0_RKT1_RT2_:
	ENTSP_lu6 0
	extsp 2
	stw r4, sp[0]
	ldw r3, r3[0]
	ldw r2, r2[0]
	ldc r11, 48
.LBB16_1:
	eq r4, r0, r1
	bt r4, .LBB16_4
	ld8u r4, r0[r3]
	eq r4, r2, r4
	bt r4, .LBB16_4
	add r0, r0, r11
	bu .LBB16_1
.LBB16_4:
	ldw r4, sp[0]
	ldaw sp, sp[2]
	retsp 0
	.cc_bottom _ZNSt3__16__findB8nn200100IPN4padl3ptp9CandidateES4_iMS3_hEET_S6_T0_RKT1_RT2_.function
.Lfunc_end16:
	.size	_ZNSt3__16__findB8nn200100IPN4padl3ptp9CandidateES4_iMS3_hEET_S6_T0_RKT1_RT2_, .Lfunc_end16-_ZNSt3__16__findB8nn200100IPN4padl3ptp9CandidateES4_iMS3_hEET_S6_T0_RKT1_RT2_

	.weak	_ZNSt3__16ranges18__min_element_implB8nn200100IPN4padl3ptp9CandidateES5_MS4_NS3_10MasterRankEZNKS0_13__max_elementclB8nn200100ITkNS0_13forward_rangeERNS_5arrayIS4_Lj5EEES7_TkNS_26indirect_strict_weak_orderINS_16__projected_implIDTclL_ZNS0_5__cpo5beginEEclsr3stdE7declvalIRT_EEEET0_E6__typeEEENS0_4lessEEENS_7_IfImplIX14borrowed_rangeISG_EEE7_SelectISI_NS0_8danglingEEEOSG_T1_SJ_EUlSS_OSJ_E_EESG_SG_SJ_RT2_RST_
	.p2align	1
	.type	_ZNSt3__16ranges18__min_element_implB8nn200100IPN4padl3ptp9CandidateES5_MS4_NS3_10MasterRankEZNKS0_13__max_elementclB8nn200100ITkNS0_13forward_rangeERNS_5arrayIS4_Lj5EEES7_TkNS_26indirect_strict_weak_orderINS_16__projected_implIDTclL_ZNS0_5__cpo5beginEEclsr3stdE7declvalIRT_EEEET0_E6__typeEEENS0_4lessEEENS_7_IfImplIX14borrowed_rangeISG_EEE7_SelectISI_NS0_8danglingEEEOSG_T1_SJ_EUlSS_OSJ_E_EESG_SG_SJ_RT2_RST_,@function
	.cc_top _ZNSt3__16ranges18__min_element_implB8nn200100IPN4padl3ptp9CandidateES5_MS4_NS3_10MasterRankEZNKS0_13__max_elementclB8nn200100ITkNS0_13forward_rangeERNS_5arrayIS4_Lj5EEES7_TkNS_26indirect_strict_weak_orderINS_16__projected_implIDTclL_ZNS0_5__cpo5beginEEclsr3stdE7declvalIRT_EEEET0_E6__typeEEENS0_4lessEEENS_7_IfImplIX14borrowed_rangeISG_EEE7_SelectISI_NS0_8danglingEEEOSG_T1_SJ_EUlSS_OSJ_E_EESG_SG_SJ_RT2_RST_.function,_ZNSt3__16ranges18__min_element_implB8nn200100IPN4padl3ptp9CandidateES5_MS4_NS3_10MasterRankEZNKS0_13__max_elementclB8nn200100ITkNS0_13forward_rangeERNS_5arrayIS4_Lj5EEES7_TkNS_26indirect_strict_weak_orderINS_16__projected_implIDTclL_ZNS0_5__cpo5beginEEclsr3stdE7declvalIRT_EEEET0_E6__typeEEENS0_4lessEEENS_7_IfImplIX14borrowed_rangeISG_EEE7_SelectISI_NS0_8danglingEEEOSG_T1_SJ_EUlSS_OSJ_E_EESG_SG_SJ_RT2_RST_
	.p2align 2
_ZNSt3__16ranges18__min_element_implB8nn200100IPN4padl3ptp9CandidateES5_MS4_NS3_10MasterRankEZNKS0_13__max_elementclB8nn200100ITkNS0_13forward_rangeERNS_5arrayIS4_Lj5EEES7_TkNS_26indirect_strict_weak_orderINS_16__projected_implIDTclL_ZNS0_5__cpo5beginEEclsr3stdE7declvalIRT_EEEET0_E6__typeEEENS0_4lessEEENS_7_IfImplIX14borrowed_rangeISG_EEE7_SelectISI_NS0_8danglingEEEOSG_T1_SJ_EUlSS_OSJ_E_EESG_SG_SJ_RT2_RST_:
	ENTSP_lu6 8
	stw r4, sp[6]
	stw r5, sp[5]
	stw r6, sp[4]
	stw r7, sp[3]
	stw r8, sp[2]
	stw r9, sp[1]
	mov r5, r3
	mov r6, r2
	mov r7, r1
	mov r4, r0
	eq r0, r4, r7
	bt r0, .LBB17_6
	ldc r8, 48
	add r9, r4, r8
.LBB17_2:
	eq r0, r9, r7
	bt r0, .LBB17_6
	ldw r0, r5[0]
	add r1, r9, r0
	add r2, r4, r0
	mov r0, r6
	bl _ZZNKSt3__16ranges13__max_elementclB8nn200100ITkNS0_13forward_rangeERNS_5arrayIN4padl3ptp9CandidateELj5EEEMS6_NS5_10MasterRankETkNS_26indirect_strict_weak_orderINS_16__projected_implIDTclL_ZNS0_5__cpo5beginEEclsr3stdE7declvalIRT_EEEET0_E6__typeEEENS0_4lessEEENS_7_IfImplIX14borrowed_rangeISE_EEE7_SelectISG_NS0_8danglingEEEOSE_T1_SH_ENKUlSQ_OSH_E_clIRS9_SV_EEbSQ_SS_
	mov r1, r9
	bt r0, .LBB17_5
	mov r1, r4
.LBB17_5:
	add r9, r9, r8
	mov r4, r1
	bu .LBB17_2
.LBB17_6:
	mov r0, r4
	ldw r9, sp[1]
	ldw r8, sp[2]
	ldw r7, sp[3]
	ldw r6, sp[4]
	ldw r5, sp[5]
	ldw r4, sp[6]
	retsp 8
	.cc_bottom _ZNSt3__16ranges18__min_element_implB8nn200100IPN4padl3ptp9CandidateES5_MS4_NS3_10MasterRankEZNKS0_13__max_elementclB8nn200100ITkNS0_13forward_rangeERNS_5arrayIS4_Lj5EEES7_TkNS_26indirect_strict_weak_orderINS_16__projected_implIDTclL_ZNS0_5__cpo5beginEEclsr3stdE7declvalIRT_EEEET0_E6__typeEEENS0_4lessEEENS_7_IfImplIX14borrowed_rangeISG_EEE7_SelectISI_NS0_8danglingEEEOSG_T1_SJ_EUlSS_OSJ_E_EESG_SG_SJ_RT2_RST_.function
.Lfunc_end17:
	.size	_ZNSt3__16ranges18__min_element_implB8nn200100IPN4padl3ptp9CandidateES5_MS4_NS3_10MasterRankEZNKS0_13__max_elementclB8nn200100ITkNS0_13forward_rangeERNS_5arrayIS4_Lj5EEES7_TkNS_26indirect_strict_weak_orderINS_16__projected_implIDTclL_ZNS0_5__cpo5beginEEclsr3stdE7declvalIRT_EEEET0_E6__typeEEENS0_4lessEEENS_7_IfImplIX14borrowed_rangeISG_EEE7_SelectISI_NS0_8danglingEEEOSG_T1_SJ_EUlSS_OSJ_E_EESG_SG_SJ_RT2_RST_, .Lfunc_end17-_ZNSt3__16ranges18__min_element_implB8nn200100IPN4padl3ptp9CandidateES5_MS4_NS3_10MasterRankEZNKS0_13__max_elementclB8nn200100ITkNS0_13forward_rangeERNS_5arrayIS4_Lj5EEES7_TkNS_26indirect_strict_weak_orderINS_16__projected_implIDTclL_ZNS0_5__cpo5beginEEclsr3stdE7declvalIRT_EEEET0_E6__typeEEENS0_4lessEEENS_7_IfImplIX14borrowed_rangeISG_EEE7_SelectISI_NS0_8danglingEEEOSG_T1_SJ_EUlSS_OSJ_E_EESG_SG_SJ_RT2_RST_

	.weak	_ZZNKSt3__16ranges13__max_elementclB8nn200100ITkNS0_13forward_rangeERNS_5arrayIN4padl3ptp9CandidateELj5EEEMS6_NS5_10MasterRankETkNS_26indirect_strict_weak_orderINS_16__projected_implIDTclL_ZNS0_5__cpo5beginEEclsr3stdE7declvalIRT_EEEET0_E6__typeEEENS0_4lessEEENS_7_IfImplIX14borrowed_rangeISE_EEE7_SelectISG_NS0_8danglingEEEOSE_T1_SH_ENKUlSQ_OSH_E_clIRS9_SV_EEbSQ_SS_
	.p2align	1
	.type	_ZZNKSt3__16ranges13__max_elementclB8nn200100ITkNS0_13forward_rangeERNS_5arrayIN4padl3ptp9CandidateELj5EEEMS6_NS5_10MasterRankETkNS_26indirect_strict_weak_orderINS_16__projected_implIDTclL_ZNS0_5__cpo5beginEEclsr3stdE7declvalIRT_EEEET0_E6__typeEEENS0_4lessEEENS_7_IfImplIX14borrowed_rangeISE_EEE7_SelectISG_NS0_8danglingEEEOSE_T1_SH_ENKUlSQ_OSH_E_clIRS9_SV_EEbSQ_SS_,@function
	.cc_top _ZZNKSt3__16ranges13__max_elementclB8nn200100ITkNS0_13forward_rangeERNS_5arrayIN4padl3ptp9CandidateELj5EEEMS6_NS5_10MasterRankETkNS_26indirect_strict_weak_orderINS_16__projected_implIDTclL_ZNS0_5__cpo5beginEEclsr3stdE7declvalIRT_EEEET0_E6__typeEEENS0_4lessEEENS_7_IfImplIX14borrowed_rangeISE_EEE7_SelectISG_NS0_8danglingEEEOSE_T1_SH_ENKUlSQ_OSH_E_clIRS9_SV_EEbSQ_SS_.function,_ZZNKSt3__16ranges13__max_elementclB8nn200100ITkNS0_13forward_rangeERNS_5arrayIN4padl3ptp9CandidateELj5EEEMS6_NS5_10MasterRankETkNS_26indirect_strict_weak_orderINS_16__projected_implIDTclL_ZNS0_5__cpo5beginEEclsr3stdE7declvalIRT_EEEET0_E6__typeEEENS0_4lessEEENS_7_IfImplIX14borrowed_rangeISE_EEE7_SelectISG_NS0_8danglingEEEOSE_T1_SH_ENKUlSQ_OSH_E_clIRS9_SV_EEbSQ_SS_
	.p2align 2
_ZZNKSt3__16ranges13__max_elementclB8nn200100ITkNS0_13forward_rangeERNS_5arrayIN4padl3ptp9CandidateELj5EEEMS6_NS5_10MasterRankETkNS_26indirect_strict_weak_orderINS_16__projected_implIDTclL_ZNS0_5__cpo5beginEEclsr3stdE7declvalIRT_EEEET0_E6__typeEEENS0_4lessEEENS_7_IfImplIX14borrowed_rangeISE_EEE7_SelectISG_NS0_8danglingEEEOSE_T1_SH_ENKUlSQ_OSH_E_clIRS9_SV_EEbSQ_SS_:
	ENTSP_lu6 2
	mov r3, r1
	ldw r0, r0[0]
	mov r1, r2
	mov r2, r3
	bl _ZNKSt3__16ranges4lessclB8nn200100IRN4padl3ptp10MasterRankES6_Q20totally_ordered_withIT_T0_EEEbOS7_OS8_
	retsp 2
	.cc_bottom _ZZNKSt3__16ranges13__max_elementclB8nn200100ITkNS0_13forward_rangeERNS_5arrayIN4padl3ptp9CandidateELj5EEEMS6_NS5_10MasterRankETkNS_26indirect_strict_weak_orderINS_16__projected_implIDTclL_ZNS0_5__cpo5beginEEclsr3stdE7declvalIRT_EEEET0_E6__typeEEENS0_4lessEEENS_7_IfImplIX14borrowed_rangeISE_EEE7_SelectISG_NS0_8danglingEEEOSE_T1_SH_ENKUlSQ_OSH_E_clIRS9_SV_EEbSQ_SS_.function
.Lfunc_end18:
	.size	_ZZNKSt3__16ranges13__max_elementclB8nn200100ITkNS0_13forward_rangeERNS_5arrayIN4padl3ptp9CandidateELj5EEEMS6_NS5_10MasterRankETkNS_26indirect_strict_weak_orderINS_16__projected_implIDTclL_ZNS0_5__cpo5beginEEclsr3stdE7declvalIRT_EEEET0_E6__typeEEENS0_4lessEEENS_7_IfImplIX14borrowed_rangeISE_EEE7_SelectISG_NS0_8danglingEEEOSE_T1_SH_ENKUlSQ_OSH_E_clIRS9_SV_EEbSQ_SS_, .Lfunc_end18-_ZZNKSt3__16ranges13__max_elementclB8nn200100ITkNS0_13forward_rangeERNS_5arrayIN4padl3ptp9CandidateELj5EEEMS6_NS5_10MasterRankETkNS_26indirect_strict_weak_orderINS_16__projected_implIDTclL_ZNS0_5__cpo5beginEEclsr3stdE7declvalIRT_EEEET0_E6__typeEEENS0_4lessEEENS_7_IfImplIX14borrowed_rangeISE_EEE7_SelectISG_NS0_8danglingEEEOSE_T1_SH_ENKUlSQ_OSH_E_clIRS9_SV_EEbSQ_SS_

	.weak	_ZNKSt3__16ranges4lessclB8nn200100IRN4padl3ptp10MasterRankES6_Q20totally_ordered_withIT_T0_EEEbOS7_OS8_
	.p2align	1
	.type	_ZNKSt3__16ranges4lessclB8nn200100IRN4padl3ptp10MasterRankES6_Q20totally_ordered_withIT_T0_EEEbOS7_OS8_,@function
	.cc_top _ZNKSt3__16ranges4lessclB8nn200100IRN4padl3ptp10MasterRankES6_Q20totally_ordered_withIT_T0_EEEbOS7_OS8_.function,_ZNKSt3__16ranges4lessclB8nn200100IRN4padl3ptp10MasterRankES6_Q20totally_ordered_withIT_T0_EEEbOS7_OS8_
	.p2align 2
_ZNKSt3__16ranges4lessclB8nn200100IRN4padl3ptp10MasterRankES6_Q20totally_ordered_withIT_T0_EEEbOS7_OS8_:
	ENTSP_lu6 4
	stw r4, sp[2]
	ldaw r4, sp[1]
	mov r0, r4
	bl _ZNK4padl3ptp10MasterRankssERKS1_
	ldc r0, 0
	ld8u r0, r4[r0]
	shr r0, r0, 7
	ldw r4, sp[2]
	retsp 4
	.cc_bottom _ZNKSt3__16ranges4lessclB8nn200100IRN4padl3ptp10MasterRankES6_Q20totally_ordered_withIT_T0_EEEbOS7_OS8_.function
.Lfunc_end19:
	.size	_ZNKSt3__16ranges4lessclB8nn200100IRN4padl3ptp10MasterRankES6_Q20totally_ordered_withIT_T0_EEEbOS7_OS8_, .Lfunc_end19-_ZNKSt3__16ranges4lessclB8nn200100IRN4padl3ptp10MasterRankES6_Q20totally_ordered_withIT_T0_EEEbOS7_OS8_

	.section	.dp.rodata,"awd",@progbits
	.cc_top _ZNSt3__16ranges5__cpo4findE.data,_ZNSt3__16ranges5__cpo4findE
	.globl	_ZNSt3__16ranges5__cpo4findE
	.weak	_ZNSt3__16ranges5__cpo4findE
	.p2align	2
	.type	_ZNSt3__16ranges5__cpo4findE,@object
	.size	_ZNSt3__16ranges5__cpo4findE, 1
_ZNSt3__16ranges5__cpo4findE:
	.space	1
	.space	3
	.cc_bottom _ZNSt3__16ranges5__cpo4findE.data
	.cc_top _ZNSt3__16ranges5__cpo11max_elementE.data,_ZNSt3__16ranges5__cpo11max_elementE
	.globl	_ZNSt3__16ranges5__cpo11max_elementE
	.weak	_ZNSt3__16ranges5__cpo11max_elementE
	.p2align	2
	.type	_ZNSt3__16ranges5__cpo11max_elementE,@object
	.size	_ZNSt3__16ranges5__cpo11max_elementE, 1
_ZNSt3__16ranges5__cpo11max_elementE:
	.space	1
	.space	3
	.cc_bottom _ZNSt3__16ranges5__cpo11max_elementE.data
	.globl	_ZN4padl3ptp10MasterRank4fromERKNS0_15AnnounceMessageE.nstackwords
	.weak	_ZN4padl3ptp10MasterRank4fromERKNS0_15AnnounceMessageE.nstackwords
	.set	_ZN4padl3ptp10MasterRank4fromERKNS0_15AnnounceMessageE.nstackwords,((__misaligned_load.nstackwords $M memmove.nstackwords) + 8)
	.globl	_ZN4padl3ptp10MasterRank4fromERKNS0_15AnnounceMessageE.maxcores
	.weak	_ZN4padl3ptp10MasterRank4fromERKNS0_15AnnounceMessageE.maxcores
	.set	_ZN4padl3ptp10MasterRank4fromERKNS0_15AnnounceMessageE.maxcores,__misaligned_load.maxcores $M memmove.maxcores $M 1
	.globl	_ZN4padl3ptp10MasterRank4fromERKNS0_15AnnounceMessageE.maxtimers
	.weak	_ZN4padl3ptp10MasterRank4fromERKNS0_15AnnounceMessageE.maxtimers
	.set	_ZN4padl3ptp10MasterRank4fromERKNS0_15AnnounceMessageE.maxtimers,__misaligned_load.maxtimers $M memmove.maxtimers $M 0
	.globl	_ZN4padl3ptp10MasterRank4fromERKNS0_15AnnounceMessageE.maxchanends
	.weak	_ZN4padl3ptp10MasterRank4fromERKNS0_15AnnounceMessageE.maxchanends
	.set	_ZN4padl3ptp10MasterRank4fromERKNS0_15AnnounceMessageE.maxchanends,__misaligned_load.maxchanends $M memmove.maxchanends $M 0
	.globl	_ZN4padl3ptp11interval_nsEaa.nstackwords
	.weak	_ZN4padl3ptp11interval_nsEaa.nstackwords
	.set	_ZN4padl3ptp11interval_nsEaa.nstackwords,((__ashldi3.nstackwords $M __lshrdi3.nstackwords) + 2)
	.globl	_ZN4padl3ptp11interval_nsEaa.maxcores
	.weak	_ZN4padl3ptp11interval_nsEaa.maxcores
	.set	_ZN4padl3ptp11interval_nsEaa.maxcores,__ashldi3.maxcores $M __lshrdi3.maxcores $M 1
	.globl	_ZN4padl3ptp11interval_nsEaa.maxtimers
	.weak	_ZN4padl3ptp11interval_nsEaa.maxtimers
	.set	_ZN4padl3ptp11interval_nsEaa.maxtimers,__ashldi3.maxtimers $M __lshrdi3.maxtimers $M 0
	.globl	_ZN4padl3ptp11interval_nsEaa.maxchanends
	.weak	_ZN4padl3ptp11interval_nsEaa.maxchanends
	.set	_ZN4padl3ptp11interval_nsEaa.maxchanends,__ashldi3.maxchanends $M __lshrdi3.maxchanends $M 0
	.globl	_ZN4padl3ptp9Candidate4fromERKNS0_15AnnounceMessageEx.nstackwords
	.weak	_ZN4padl3ptp9Candidate4fromERKNS0_15AnnounceMessageEx.nstackwords
	.set	_ZN4padl3ptp9Candidate4fromERKNS0_15AnnounceMessageEx.nstackwords,((_ZN4padl3ptp10MasterRank4fromERKNS0_15AnnounceMessageE.nstackwords $M _ZN4padl3ptp11interval_nsEaa.nstackwords) + 6)
	.globl	_ZN4padl3ptp9Candidate4fromERKNS0_15AnnounceMessageEx.maxcores
	.weak	_ZN4padl3ptp9Candidate4fromERKNS0_15AnnounceMessageEx.maxcores
	.set	_ZN4padl3ptp9Candidate4fromERKNS0_15AnnounceMessageEx.maxcores,_ZN4padl3ptp10MasterRank4fromERKNS0_15AnnounceMessageE.maxcores $M _ZN4padl3ptp11interval_nsEaa.maxcores $M 1
	.globl	_ZN4padl3ptp9Candidate4fromERKNS0_15AnnounceMessageEx.maxtimers
	.weak	_ZN4padl3ptp9Candidate4fromERKNS0_15AnnounceMessageEx.maxtimers
	.set	_ZN4padl3ptp9Candidate4fromERKNS0_15AnnounceMessageEx.maxtimers,_ZN4padl3ptp10MasterRank4fromERKNS0_15AnnounceMessageE.maxtimers $M _ZN4padl3ptp11interval_nsEaa.maxtimers $M 0
	.globl	_ZN4padl3ptp9Candidate4fromERKNS0_15AnnounceMessageEx.maxchanends
	.weak	_ZN4padl3ptp9Candidate4fromERKNS0_15AnnounceMessageEx.maxchanends
	.set	_ZN4padl3ptp9Candidate4fromERKNS0_15AnnounceMessageEx.maxchanends,_ZN4padl3ptp10MasterRank4fromERKNS0_15AnnounceMessageE.maxchanends $M _ZN4padl3ptp11interval_nsEaa.maxchanends $M 0
	.globl	_ZNK4padl3ptp9Candidate7is_fromERKNS0_12PortIdentityE.nstackwords
	.weak	_ZNK4padl3ptp9Candidate7is_fromERKNS0_12PortIdentityE.nstackwords
	.set	_ZNK4padl3ptp9Candidate7is_fromERKNS0_12PortIdentityE.nstackwords,((__misaligned_load.nstackwords) + 8)
	.globl	_ZNK4padl3ptp9Candidate7is_fromERKNS0_12PortIdentityE.maxcores
	.weak	_ZNK4padl3ptp9Candidate7is_fromERKNS0_12PortIdentityE.maxcores
	.set	_ZNK4padl3ptp9Candidate7is_fromERKNS0_12PortIdentityE.maxcores,__misaligned_load.maxcores $M 1
	.globl	_ZNK4padl3ptp9Candidate7is_fromERKNS0_12PortIdentityE.maxtimers
	.weak	_ZNK4padl3ptp9Candidate7is_fromERKNS0_12PortIdentityE.maxtimers
	.set	_ZNK4padl3ptp9Candidate7is_fromERKNS0_12PortIdentityE.maxtimers,__misaligned_load.maxtimers $M 0
	.globl	_ZNK4padl3ptp9Candidate7is_fromERKNS0_12PortIdentityE.maxchanends
	.weak	_ZNK4padl3ptp9Candidate7is_fromERKNS0_12PortIdentityE.maxchanends
	.set	_ZNK4padl3ptp9Candidate7is_fromERKNS0_12PortIdentityE.maxchanends,__misaligned_load.maxchanends $M 0
	.globl	_ZNK4padl3ptp9Candidate9is_recentExi.nstackwords
	.weak	_ZNK4padl3ptp9Candidate9is_recentExi.nstackwords
	.set	_ZNK4padl3ptp9Candidate9is_recentExi.nstackwords,4
	.globl	_ZNK4padl3ptp9Candidate9is_recentExi.maxcores
	.weak	_ZNK4padl3ptp9Candidate9is_recentExi.maxcores
	.set	_ZNK4padl3ptp9Candidate9is_recentExi.maxcores,1
	.globl	_ZNK4padl3ptp9Candidate9is_recentExi.maxtimers
	.weak	_ZNK4padl3ptp9Candidate9is_recentExi.maxtimers
	.set	_ZNK4padl3ptp9Candidate9is_recentExi.maxtimers,0
	.globl	_ZNK4padl3ptp9Candidate9is_recentExi.maxchanends
	.weak	_ZNK4padl3ptp9Candidate9is_recentExi.maxchanends
	.set	_ZNK4padl3ptp9Candidate9is_recentExi.maxchanends,0
	.globl	_ZN4padl3ptp14CandidateTable4findERKNS0_12PortIdentityE.nstackwords
	.weak	_ZN4padl3ptp14CandidateTable4findERKNS0_12PortIdentityE.nstackwords
	.set	_ZN4padl3ptp14CandidateTable4findERKNS0_12PortIdentityE.nstackwords,((_ZNK4padl3ptp9Candidate7is_fromERKNS0_12PortIdentityE.nstackwords) + 8)
	.globl	_ZN4padl3ptp14CandidateTable4findERKNS0_12PortIdentityE.maxcores
	.weak	_ZN4padl3ptp14CandidateTable4findERKNS0_12PortIdentityE.maxcores
	.set	_ZN4padl3ptp14CandidateTable4findERKNS0_12PortIdentityE.maxcores,_ZNK4padl3ptp9Candidate7is_fromERKNS0_12PortIdentityE.maxcores $M 1
	.globl	_ZN4padl3ptp14CandidateTable4findERKNS0_12PortIdentityE.maxtimers
	.weak	_ZN4padl3ptp14CandidateTable4findERKNS0_12PortIdentityE.maxtimers
	.set	_ZN4padl3ptp14CandidateTable4findERKNS0_12PortIdentityE.maxtimers,_ZNK4padl3ptp9Candidate7is_fromERKNS0_12PortIdentityE.maxtimers $M 0
	.globl	_ZN4padl3ptp14CandidateTable4findERKNS0_12PortIdentityE.maxchanends
	.weak	_ZN4padl3ptp14CandidateTable4findERKNS0_12PortIdentityE.maxchanends
	.set	_ZN4padl3ptp14CandidateTable4findERKNS0_12PortIdentityE.maxchanends,_ZNK4padl3ptp9Candidate7is_fromERKNS0_12PortIdentityE.maxchanends $M 0
	.globl	_ZN4padl3ptp14CandidateTable10make_placeERKNS0_10MasterRankEx.nstackwords
	.weak	_ZN4padl3ptp14CandidateTable10make_placeERKNS0_10MasterRankEx.nstackwords
	.set	_ZN4padl3ptp14CandidateTable10make_placeERKNS0_10MasterRankEx.nstackwords,((_ZNK4padl3ptp10MasterRankssERKS1_.nstackwords $M _ZNKSt3__16ranges13__max_elementclB8nn200100ITkNS0_13forward_rangeERNS_5arrayIN4padl3ptp9CandidateELj5EEEMS6_NS5_10MasterRankETkNS_26indirect_strict_weak_orderINS_16__projected_implIDTclL_ZNS0_5__cpo5beginEEclsr3stdE7declvalIRT_EEEET0_E6__typeEEENS0_4lessEEENS_7_IfImplIX14borrowed_rangeISE_EEE7_SelectISG_NS0_8danglingEEEOSE_T1_SH_.nstackwords $M _ZNKSt3__16ranges6__findclB8nn200100ITkNS0_11input_rangeERNS_5arrayIN4padl3ptp9CandidateELj5EEEiMS6_hQ25indirect_binary_predicateINS0_8equal_toENS_16__projected_implIDTclL_ZNS0_5__cpo5beginEEclsr3stdE7declvalIRT_EEEET1_E6__typeEPKT0_EEENS_7_IfImplIX14borrowed_rangeISD_EEE7_SelectISF_NS0_8danglingEEEOSD_RSK_SG_.nstackwords) + 12)
	.globl	_ZN4padl3ptp14CandidateTable10make_placeERKNS0_10MasterRankEx.maxcores
	.weak	_ZN4padl3ptp14CandidateTable10make_placeERKNS0_10MasterRankEx.maxcores
	.set	_ZN4padl3ptp14CandidateTable10make_placeERKNS0_10MasterRankEx.maxcores,_ZNK4padl3ptp10MasterRankssERKS1_.maxcores $M _ZNKSt3__16ranges13__max_elementclB8nn200100ITkNS0_13forward_rangeERNS_5arrayIN4padl3ptp9CandidateELj5EEEMS6_NS5_10MasterRankETkNS_26indirect_strict_weak_orderINS_16__projected_implIDTclL_ZNS0_5__cpo5beginEEclsr3stdE7declvalIRT_EEEET0_E6__typeEEENS0_4lessEEENS_7_IfImplIX14borrowed_rangeISE_EEE7_SelectISG_NS0_8danglingEEEOSE_T1_SH_.maxcores $M _ZNKSt3__16ranges6__findclB8nn200100ITkNS0_11input_rangeERNS_5arrayIN4padl3ptp9CandidateELj5EEEiMS6_hQ25indirect_binary_predicateINS0_8equal_toENS_16__projected_implIDTclL_ZNS0_5__cpo5beginEEclsr3stdE7declvalIRT_EEEET1_E6__typeEPKT0_EEENS_7_IfImplIX14borrowed_rangeISD_EEE7_SelectISF_NS0_8danglingEEEOSD_RSK_SG_.maxcores $M 1
	.globl	_ZN4padl3ptp14CandidateTable10make_placeERKNS0_10MasterRankEx.maxtimers
	.weak	_ZN4padl3ptp14CandidateTable10make_placeERKNS0_10MasterRankEx.maxtimers
	.set	_ZN4padl3ptp14CandidateTable10make_placeERKNS0_10MasterRankEx.maxtimers,_ZNK4padl3ptp10MasterRankssERKS1_.maxtimers $M _ZNKSt3__16ranges13__max_elementclB8nn200100ITkNS0_13forward_rangeERNS_5arrayIN4padl3ptp9CandidateELj5EEEMS6_NS5_10MasterRankETkNS_26indirect_strict_weak_orderINS_16__projected_implIDTclL_ZNS0_5__cpo5beginEEclsr3stdE7declvalIRT_EEEET0_E6__typeEEENS0_4lessEEENS_7_IfImplIX14borrowed_rangeISE_EEE7_SelectISG_NS0_8danglingEEEOSE_T1_SH_.maxtimers $M _ZNKSt3__16ranges6__findclB8nn200100ITkNS0_11input_rangeERNS_5arrayIN4padl3ptp9CandidateELj5EEEiMS6_hQ25indirect_binary_predicateINS0_8equal_toENS_16__projected_implIDTclL_ZNS0_5__cpo5beginEEclsr3stdE7declvalIRT_EEEET1_E6__typeEPKT0_EEENS_7_IfImplIX14borrowed_rangeISD_EEE7_SelectISF_NS0_8danglingEEEOSD_RSK_SG_.maxtimers $M 0
	.globl	_ZN4padl3ptp14CandidateTable10make_placeERKNS0_10MasterRankEx.maxchanends
	.weak	_ZN4padl3ptp14CandidateTable10make_placeERKNS0_10MasterRankEx.maxchanends
	.set	_ZN4padl3ptp14CandidateTable10make_placeERKNS0_10MasterRankEx.maxchanends,_ZNK4padl3ptp10MasterRankssERKS1_.maxchanends $M _ZNKSt3__16ranges13__max_elementclB8nn200100ITkNS0_13forward_rangeERNS_5arrayIN4padl3ptp9CandidateELj5EEEMS6_NS5_10MasterRankETkNS_26indirect_strict_weak_orderINS_16__projected_implIDTclL_ZNS0_5__cpo5beginEEclsr3stdE7declvalIRT_EEEET0_E6__typeEEENS0_4lessEEENS_7_IfImplIX14borrowed_rangeISE_EEE7_SelectISG_NS0_8danglingEEEOSE_T1_SH_.maxchanends $M _ZNKSt3__16ranges6__findclB8nn200100ITkNS0_11input_rangeERNS_5arrayIN4padl3ptp9CandidateELj5EEEiMS6_hQ25indirect_binary_predicateINS0_8equal_toENS_16__projected_implIDTclL_ZNS0_5__cpo5beginEEclsr3stdE7declvalIRT_EEEET1_E6__typeEPKT0_EEENS_7_IfImplIX14borrowed_rangeISD_EEE7_SelectISF_NS0_8danglingEEEOSD_RSK_SG_.maxchanends $M 0
	.globl	_ZNKSt3__16ranges6__findclB8nn200100ITkNS0_11input_rangeERNS_5arrayIN4padl3ptp9CandidateELj5EEEiMS6_hQ25indirect_binary_predicateINS0_8equal_toENS_16__projected_implIDTclL_ZNS0_5__cpo5beginEEclsr3stdE7declvalIRT_EEEET1_E6__typeEPKT0_EEENS_7_IfImplIX14borrowed_rangeISD_EEE7_SelectISF_NS0_8danglingEEEOSD_RSK_SG_.nstackwords
	.weak	_ZNKSt3__16ranges6__findclB8nn200100ITkNS0_11input_rangeERNS_5arrayIN4padl3ptp9CandidateELj5EEEiMS6_hQ25indirect_binary_predicateINS0_8equal_toENS_16__projected_implIDTclL_ZNS0_5__cpo5beginEEclsr3stdE7declvalIRT_EEEET1_E6__typeEPKT0_EEENS_7_IfImplIX14borrowed_rangeISD_EEE7_SelectISF_NS0_8danglingEEEOSD_RSK_SG_.nstackwords
	.set	_ZNKSt3__16ranges6__findclB8nn200100ITkNS0_11input_rangeERNS_5arrayIN4padl3ptp9CandidateELj5EEEiMS6_hQ25indirect_binary_predicateINS0_8equal_toENS_16__projected_implIDTclL_ZNS0_5__cpo5beginEEclsr3stdE7declvalIRT_EEEET1_E6__typeEPKT0_EEENS_7_IfImplIX14borrowed_rangeISD_EEE7_SelectISF_NS0_8danglingEEEOSD_RSK_SG_.nstackwords,((_ZNSt3__16ranges6__find13__find_unwrapB8nn200100IPN4padl3ptp9CandidateES6_iMS5_hEET_S8_T0_RKT1_RT2_.nstackwords) + 2)
	.globl	_ZNKSt3__16ranges6__findclB8nn200100ITkNS0_11input_rangeERNS_5arrayIN4padl3ptp9CandidateELj5EEEiMS6_hQ25indirect_binary_predicateINS0_8equal_toENS_16__projected_implIDTclL_ZNS0_5__cpo5beginEEclsr3stdE7declvalIRT_EEEET1_E6__typeEPKT0_EEENS_7_IfImplIX14borrowed_rangeISD_EEE7_SelectISF_NS0_8danglingEEEOSD_RSK_SG_.maxcores
	.weak	_ZNKSt3__16ranges6__findclB8nn200100ITkNS0_11input_rangeERNS_5arrayIN4padl3ptp9CandidateELj5EEEiMS6_hQ25indirect_binary_predicateINS0_8equal_toENS_16__projected_implIDTclL_ZNS0_5__cpo5beginEEclsr3stdE7declvalIRT_EEEET1_E6__typeEPKT0_EEENS_7_IfImplIX14borrowed_rangeISD_EEE7_SelectISF_NS0_8danglingEEEOSD_RSK_SG_.maxcores
	.set	_ZNKSt3__16ranges6__findclB8nn200100ITkNS0_11input_rangeERNS_5arrayIN4padl3ptp9CandidateELj5EEEiMS6_hQ25indirect_binary_predicateINS0_8equal_toENS_16__projected_implIDTclL_ZNS0_5__cpo5beginEEclsr3stdE7declvalIRT_EEEET1_E6__typeEPKT0_EEENS_7_IfImplIX14borrowed_rangeISD_EEE7_SelectISF_NS0_8danglingEEEOSD_RSK_SG_.maxcores,_ZNSt3__16ranges6__find13__find_unwrapB8nn200100IPN4padl3ptp9CandidateES6_iMS5_hEET_S8_T0_RKT1_RT2_.maxcores $M 1
	.globl	_ZNKSt3__16ranges6__findclB8nn200100ITkNS0_11input_rangeERNS_5arrayIN4padl3ptp9CandidateELj5EEEiMS6_hQ25indirect_binary_predicateINS0_8equal_toENS_16__projected_implIDTclL_ZNS0_5__cpo5beginEEclsr3stdE7declvalIRT_EEEET1_E6__typeEPKT0_EEENS_7_IfImplIX14borrowed_rangeISD_EEE7_SelectISF_NS0_8danglingEEEOSD_RSK_SG_.maxtimers
	.weak	_ZNKSt3__16ranges6__findclB8nn200100ITkNS0_11input_rangeERNS_5arrayIN4padl3ptp9CandidateELj5EEEiMS6_hQ25indirect_binary_predicateINS0_8equal_toENS_16__projected_implIDTclL_ZNS0_5__cpo5beginEEclsr3stdE7declvalIRT_EEEET1_E6__typeEPKT0_EEENS_7_IfImplIX14borrowed_rangeISD_EEE7_SelectISF_NS0_8danglingEEEOSD_RSK_SG_.maxtimers
	.set	_ZNKSt3__16ranges6__findclB8nn200100ITkNS0_11input_rangeERNS_5arrayIN4padl3ptp9CandidateELj5EEEiMS6_hQ25indirect_binary_predicateINS0_8equal_toENS_16__projected_implIDTclL_ZNS0_5__cpo5beginEEclsr3stdE7declvalIRT_EEEET1_E6__typeEPKT0_EEENS_7_IfImplIX14borrowed_rangeISD_EEE7_SelectISF_NS0_8danglingEEEOSD_RSK_SG_.maxtimers,_ZNSt3__16ranges6__find13__find_unwrapB8nn200100IPN4padl3ptp9CandidateES6_iMS5_hEET_S8_T0_RKT1_RT2_.maxtimers $M 0
	.globl	_ZNKSt3__16ranges6__findclB8nn200100ITkNS0_11input_rangeERNS_5arrayIN4padl3ptp9CandidateELj5EEEiMS6_hQ25indirect_binary_predicateINS0_8equal_toENS_16__projected_implIDTclL_ZNS0_5__cpo5beginEEclsr3stdE7declvalIRT_EEEET1_E6__typeEPKT0_EEENS_7_IfImplIX14borrowed_rangeISD_EEE7_SelectISF_NS0_8danglingEEEOSD_RSK_SG_.maxchanends
	.weak	_ZNKSt3__16ranges6__findclB8nn200100ITkNS0_11input_rangeERNS_5arrayIN4padl3ptp9CandidateELj5EEEiMS6_hQ25indirect_binary_predicateINS0_8equal_toENS_16__projected_implIDTclL_ZNS0_5__cpo5beginEEclsr3stdE7declvalIRT_EEEET1_E6__typeEPKT0_EEENS_7_IfImplIX14borrowed_rangeISD_EEE7_SelectISF_NS0_8danglingEEEOSD_RSK_SG_.maxchanends
	.set	_ZNKSt3__16ranges6__findclB8nn200100ITkNS0_11input_rangeERNS_5arrayIN4padl3ptp9CandidateELj5EEEiMS6_hQ25indirect_binary_predicateINS0_8equal_toENS_16__projected_implIDTclL_ZNS0_5__cpo5beginEEclsr3stdE7declvalIRT_EEEET1_E6__typeEPKT0_EEENS_7_IfImplIX14borrowed_rangeISD_EEE7_SelectISF_NS0_8danglingEEEOSD_RSK_SG_.maxchanends,_ZNSt3__16ranges6__find13__find_unwrapB8nn200100IPN4padl3ptp9CandidateES6_iMS5_hEET_S8_T0_RKT1_RT2_.maxchanends $M 0
	.globl	_ZNKSt3__16ranges13__max_elementclB8nn200100ITkNS0_13forward_rangeERNS_5arrayIN4padl3ptp9CandidateELj5EEEMS6_NS5_10MasterRankETkNS_26indirect_strict_weak_orderINS_16__projected_implIDTclL_ZNS0_5__cpo5beginEEclsr3stdE7declvalIRT_EEEET0_E6__typeEEENS0_4lessEEENS_7_IfImplIX14borrowed_rangeISE_EEE7_SelectISG_NS0_8danglingEEEOSE_T1_SH_.nstackwords
	.weak	_ZNKSt3__16ranges13__max_elementclB8nn200100ITkNS0_13forward_rangeERNS_5arrayIN4padl3ptp9CandidateELj5EEEMS6_NS5_10MasterRankETkNS_26indirect_strict_weak_orderINS_16__projected_implIDTclL_ZNS0_5__cpo5beginEEclsr3stdE7declvalIRT_EEEET0_E6__typeEEENS0_4lessEEENS_7_IfImplIX14borrowed_rangeISE_EEE7_SelectISG_NS0_8danglingEEEOSE_T1_SH_.nstackwords
	.set	_ZNKSt3__16ranges13__max_elementclB8nn200100ITkNS0_13forward_rangeERNS_5arrayIN4padl3ptp9CandidateELj5EEEMS6_NS5_10MasterRankETkNS_26indirect_strict_weak_orderINS_16__projected_implIDTclL_ZNS0_5__cpo5beginEEclsr3stdE7declvalIRT_EEEET0_E6__typeEEENS0_4lessEEENS_7_IfImplIX14borrowed_rangeISE_EEE7_SelectISG_NS0_8danglingEEEOSE_T1_SH_.nstackwords,((_ZNSt3__16ranges18__min_element_implB8nn200100IPN4padl3ptp9CandidateES5_MS4_NS3_10MasterRankEZNKS0_13__max_elementclB8nn200100ITkNS0_13forward_rangeERNS_5arrayIS4_Lj5EEES7_TkNS_26indirect_strict_weak_orderINS_16__projected_implIDTclL_ZNS0_5__cpo5beginEEclsr3stdE7declvalIRT_EEEET0_E6__typeEEENS0_4lessEEENS_7_IfImplIX14borrowed_rangeISG_EEE7_SelectISI_NS0_8danglingEEEOSG_T1_SJ_EUlSS_OSJ_E_EESG_SG_SJ_RT2_RST_.nstackwords) + 4)
	.globl	_ZNKSt3__16ranges13__max_elementclB8nn200100ITkNS0_13forward_rangeERNS_5arrayIN4padl3ptp9CandidateELj5EEEMS6_NS5_10MasterRankETkNS_26indirect_strict_weak_orderINS_16__projected_implIDTclL_ZNS0_5__cpo5beginEEclsr3stdE7declvalIRT_EEEET0_E6__typeEEENS0_4lessEEENS_7_IfImplIX14borrowed_rangeISE_EEE7_SelectISG_NS0_8danglingEEEOSE_T1_SH_.maxcores
	.weak	_ZNKSt3__16ranges13__max_elementclB8nn200100ITkNS0_13forward_rangeERNS_5arrayIN4padl3ptp9CandidateELj5EEEMS6_NS5_10MasterRankETkNS_26indirect_strict_weak_orderINS_16__projected_implIDTclL_ZNS0_5__cpo5beginEEclsr3stdE7declvalIRT_EEEET0_E6__typeEEENS0_4lessEEENS_7_IfImplIX14borrowed_rangeISE_EEE7_SelectISG_NS0_8danglingEEEOSE_T1_SH_.maxcores
	.set	_ZNKSt3__16ranges13__max_elementclB8nn200100ITkNS0_13forward_rangeERNS_5arrayIN4padl3ptp9CandidateELj5EEEMS6_NS5_10MasterRankETkNS_26indirect_strict_weak_orderINS_16__projected_implIDTclL_ZNS0_5__cpo5beginEEclsr3stdE7declvalIRT_EEEET0_E6__typeEEENS0_4lessEEENS_7_IfImplIX14borrowed_rangeISE_EEE7_SelectISG_NS0_8danglingEEEOSE_T1_SH_.maxcores,_ZNSt3__16ranges18__min_element_implB8nn200100IPN4padl3ptp9CandidateES5_MS4_NS3_10MasterRankEZNKS0_13__max_elementclB8nn200100ITkNS0_13forward_rangeERNS_5arrayIS4_Lj5EEES7_TkNS_26indirect_strict_weak_orderINS_16__projected_implIDTclL_ZNS0_5__cpo5beginEEclsr3stdE7declvalIRT_EEEET0_E6__typeEEENS0_4lessEEENS_7_IfImplIX14borrowed_rangeISG_EEE7_SelectISI_NS0_8danglingEEEOSG_T1_SJ_EUlSS_OSJ_E_EESG_SG_SJ_RT2_RST_.maxcores $M 1
	.globl	_ZNKSt3__16ranges13__max_elementclB8nn200100ITkNS0_13forward_rangeERNS_5arrayIN4padl3ptp9CandidateELj5EEEMS6_NS5_10MasterRankETkNS_26indirect_strict_weak_orderINS_16__projected_implIDTclL_ZNS0_5__cpo5beginEEclsr3stdE7declvalIRT_EEEET0_E6__typeEEENS0_4lessEEENS_7_IfImplIX14borrowed_rangeISE_EEE7_SelectISG_NS0_8danglingEEEOSE_T1_SH_.maxtimers
	.weak	_ZNKSt3__16ranges13__max_elementclB8nn200100ITkNS0_13forward_rangeERNS_5arrayIN4padl3ptp9CandidateELj5EEEMS6_NS5_10MasterRankETkNS_26indirect_strict_weak_orderINS_16__projected_implIDTclL_ZNS0_5__cpo5beginEEclsr3stdE7declvalIRT_EEEET0_E6__typeEEENS0_4lessEEENS_7_IfImplIX14borrowed_rangeISE_EEE7_SelectISG_NS0_8danglingEEEOSE_T1_SH_.maxtimers
	.set	_ZNKSt3__16ranges13__max_elementclB8nn200100ITkNS0_13forward_rangeERNS_5arrayIN4padl3ptp9CandidateELj5EEEMS6_NS5_10MasterRankETkNS_26indirect_strict_weak_orderINS_16__projected_implIDTclL_ZNS0_5__cpo5beginEEclsr3stdE7declvalIRT_EEEET0_E6__typeEEENS0_4lessEEENS_7_IfImplIX14borrowed_rangeISE_EEE7_SelectISG_NS0_8danglingEEEOSE_T1_SH_.maxtimers,_ZNSt3__16ranges18__min_element_implB8nn200100IPN4padl3ptp9CandidateES5_MS4_NS3_10MasterRankEZNKS0_13__max_elementclB8nn200100ITkNS0_13forward_rangeERNS_5arrayIS4_Lj5EEES7_TkNS_26indirect_strict_weak_orderINS_16__projected_implIDTclL_ZNS0_5__cpo5beginEEclsr3stdE7declvalIRT_EEEET0_E6__typeEEENS0_4lessEEENS_7_IfImplIX14borrowed_rangeISG_EEE7_SelectISI_NS0_8danglingEEEOSG_T1_SJ_EUlSS_OSJ_E_EESG_SG_SJ_RT2_RST_.maxtimers $M 0
	.globl	_ZNKSt3__16ranges13__max_elementclB8nn200100ITkNS0_13forward_rangeERNS_5arrayIN4padl3ptp9CandidateELj5EEEMS6_NS5_10MasterRankETkNS_26indirect_strict_weak_orderINS_16__projected_implIDTclL_ZNS0_5__cpo5beginEEclsr3stdE7declvalIRT_EEEET0_E6__typeEEENS0_4lessEEENS_7_IfImplIX14borrowed_rangeISE_EEE7_SelectISG_NS0_8danglingEEEOSE_T1_SH_.maxchanends
	.weak	_ZNKSt3__16ranges13__max_elementclB8nn200100ITkNS0_13forward_rangeERNS_5arrayIN4padl3ptp9CandidateELj5EEEMS6_NS5_10MasterRankETkNS_26indirect_strict_weak_orderINS_16__projected_implIDTclL_ZNS0_5__cpo5beginEEclsr3stdE7declvalIRT_EEEET0_E6__typeEEENS0_4lessEEENS_7_IfImplIX14borrowed_rangeISE_EEE7_SelectISG_NS0_8danglingEEEOSE_T1_SH_.maxchanends
	.set	_ZNKSt3__16ranges13__max_elementclB8nn200100ITkNS0_13forward_rangeERNS_5arrayIN4padl3ptp9CandidateELj5EEEMS6_NS5_10MasterRankETkNS_26indirect_strict_weak_orderINS_16__projected_implIDTclL_ZNS0_5__cpo5beginEEclsr3stdE7declvalIRT_EEEET0_E6__typeEEENS0_4lessEEENS_7_IfImplIX14borrowed_rangeISE_EEE7_SelectISG_NS0_8danglingEEEOSE_T1_SH_.maxchanends,_ZNSt3__16ranges18__min_element_implB8nn200100IPN4padl3ptp9CandidateES5_MS4_NS3_10MasterRankEZNKS0_13__max_elementclB8nn200100ITkNS0_13forward_rangeERNS_5arrayIS4_Lj5EEES7_TkNS_26indirect_strict_weak_orderINS_16__projected_implIDTclL_ZNS0_5__cpo5beginEEclsr3stdE7declvalIRT_EEEET0_E6__typeEEENS0_4lessEEENS_7_IfImplIX14borrowed_rangeISG_EEE7_SelectISI_NS0_8danglingEEEOSG_T1_SJ_EUlSS_OSJ_E_EESG_SG_SJ_RT2_RST_.maxchanends $M 0
	.globl	_ZNK4padl3ptp10MasterRankssERKS1_.nstackwords
	.weak	_ZNK4padl3ptp10MasterRankssERKS1_.nstackwords
	.set	_ZNK4padl3ptp10MasterRankssERKS1_.nstackwords,((__misaligned_load.nstackwords) + 8)
	.globl	_ZNK4padl3ptp10MasterRankssERKS1_.maxcores
	.weak	_ZNK4padl3ptp10MasterRankssERKS1_.maxcores
	.set	_ZNK4padl3ptp10MasterRankssERKS1_.maxcores,__misaligned_load.maxcores $M 1
	.globl	_ZNK4padl3ptp10MasterRankssERKS1_.maxtimers
	.weak	_ZNK4padl3ptp10MasterRankssERKS1_.maxtimers
	.set	_ZNK4padl3ptp10MasterRankssERKS1_.maxtimers,__misaligned_load.maxtimers $M 0
	.globl	_ZNK4padl3ptp10MasterRankssERKS1_.maxchanends
	.weak	_ZNK4padl3ptp10MasterRankssERKS1_.maxchanends
	.set	_ZNK4padl3ptp10MasterRankssERKS1_.maxchanends,__misaligned_load.maxchanends $M 0
	.globl	_ZN4padl3ptp14CandidateTable4noteERKNS0_15AnnounceMessageEx.nstackwords
	.weak	_ZN4padl3ptp14CandidateTable4noteERKNS0_15AnnounceMessageEx.nstackwords
	.set	_ZN4padl3ptp14CandidateTable4noteERKNS0_15AnnounceMessageEx.nstackwords,((_ZN4padl3ptp14CandidateTable10make_placeERKNS0_10MasterRankEx.nstackwords $M _ZN4padl3ptp14CandidateTable4findERKNS0_12PortIdentityE.nstackwords $M _ZN4padl3ptp9Candidate4fromERKNS0_15AnnounceMessageEx.nstackwords $M __memcpy_4.nstackwords) + 18)
	.globl	_ZN4padl3ptp14CandidateTable4noteERKNS0_15AnnounceMessageEx.maxcores
	.weak	_ZN4padl3ptp14CandidateTable4noteERKNS0_15AnnounceMessageEx.maxcores
	.set	_ZN4padl3ptp14CandidateTable4noteERKNS0_15AnnounceMessageEx.maxcores,_ZN4padl3ptp14CandidateTable10make_placeERKNS0_10MasterRankEx.maxcores $M _ZN4padl3ptp14CandidateTable4findERKNS0_12PortIdentityE.maxcores $M _ZN4padl3ptp9Candidate4fromERKNS0_15AnnounceMessageEx.maxcores $M __memcpy_4.maxcores $M 1
	.globl	_ZN4padl3ptp14CandidateTable4noteERKNS0_15AnnounceMessageEx.maxtimers
	.weak	_ZN4padl3ptp14CandidateTable4noteERKNS0_15AnnounceMessageEx.maxtimers
	.set	_ZN4padl3ptp14CandidateTable4noteERKNS0_15AnnounceMessageEx.maxtimers,_ZN4padl3ptp14CandidateTable10make_placeERKNS0_10MasterRankEx.maxtimers $M _ZN4padl3ptp14CandidateTable4findERKNS0_12PortIdentityE.maxtimers $M _ZN4padl3ptp9Candidate4fromERKNS0_15AnnounceMessageEx.maxtimers $M __memcpy_4.maxtimers $M 0
	.globl	_ZN4padl3ptp14CandidateTable4noteERKNS0_15AnnounceMessageEx.maxchanends
	.weak	_ZN4padl3ptp14CandidateTable4noteERKNS0_15AnnounceMessageEx.maxchanends
	.set	_ZN4padl3ptp14CandidateTable4noteERKNS0_15AnnounceMessageEx.maxchanends,_ZN4padl3ptp14CandidateTable10make_placeERKNS0_10MasterRankEx.maxchanends $M _ZN4padl3ptp14CandidateTable4findERKNS0_12PortIdentityE.maxchanends $M _ZN4padl3ptp9Candidate4fromERKNS0_15AnnounceMessageEx.maxchanends $M __memcpy_4.maxchanends $M 0
	.globl	_ZN4padl3ptp14CandidateTable6removeERKNS0_12PortIdentityE.nstackwords
	.weak	_ZN4padl3ptp14CandidateTable6removeERKNS0_12PortIdentityE.nstackwords
	.set	_ZN4padl3ptp14CandidateTable6removeERKNS0_12PortIdentityE.nstackwords,((_ZN4padl3ptp14CandidateTable4findERKNS0_12PortIdentityE.nstackwords $M __misaligned_store.nstackwords $M memset.nstackwords) + 4)
	.globl	_ZN4padl3ptp14CandidateTable6removeERKNS0_12PortIdentityE.maxcores
	.weak	_ZN4padl3ptp14CandidateTable6removeERKNS0_12PortIdentityE.maxcores
	.set	_ZN4padl3ptp14CandidateTable6removeERKNS0_12PortIdentityE.maxcores,_ZN4padl3ptp14CandidateTable4findERKNS0_12PortIdentityE.maxcores $M __misaligned_store.maxcores $M memset.maxcores $M 1
	.globl	_ZN4padl3ptp14CandidateTable6removeERKNS0_12PortIdentityE.maxtimers
	.weak	_ZN4padl3ptp14CandidateTable6removeERKNS0_12PortIdentityE.maxtimers
	.set	_ZN4padl3ptp14CandidateTable6removeERKNS0_12PortIdentityE.maxtimers,_ZN4padl3ptp14CandidateTable4findERKNS0_12PortIdentityE.maxtimers $M __misaligned_store.maxtimers $M memset.maxtimers $M 0
	.globl	_ZN4padl3ptp14CandidateTable6removeERKNS0_12PortIdentityE.maxchanends
	.weak	_ZN4padl3ptp14CandidateTable6removeERKNS0_12PortIdentityE.maxchanends
	.set	_ZN4padl3ptp14CandidateTable6removeERKNS0_12PortIdentityE.maxchanends,_ZN4padl3ptp14CandidateTable4findERKNS0_12PortIdentityE.maxchanends $M __misaligned_store.maxchanends $M memset.maxchanends $M 0
	.globl	_ZN4padl3ptp14CandidateTable6expireEx.nstackwords
	.weak	_ZN4padl3ptp14CandidateTable6expireEx.nstackwords
	.set	_ZN4padl3ptp14CandidateTable6expireEx.nstackwords,((__misaligned_store.nstackwords $M memset.nstackwords) + 10)
	.globl	_ZN4padl3ptp14CandidateTable6expireEx.maxcores
	.weak	_ZN4padl3ptp14CandidateTable6expireEx.maxcores
	.set	_ZN4padl3ptp14CandidateTable6expireEx.maxcores,__misaligned_store.maxcores $M memset.maxcores $M 1
	.globl	_ZN4padl3ptp14CandidateTable6expireEx.maxtimers
	.weak	_ZN4padl3ptp14CandidateTable6expireEx.maxtimers
	.set	_ZN4padl3ptp14CandidateTable6expireEx.maxtimers,__misaligned_store.maxtimers $M memset.maxtimers $M 0
	.globl	_ZN4padl3ptp14CandidateTable6expireEx.maxchanends
	.weak	_ZN4padl3ptp14CandidateTable6expireEx.maxchanends
	.set	_ZN4padl3ptp14CandidateTable6expireEx.maxchanends,__misaligned_store.maxchanends $M memset.maxchanends $M 0
	.globl	_ZNK4padl3ptp14CandidateTable14longest_windowEv.nstackwords
	.weak	_ZNK4padl3ptp14CandidateTable14longest_windowEv.nstackwords
	.set	_ZNK4padl3ptp14CandidateTable14longest_windowEv.nstackwords,6
	.globl	_ZNK4padl3ptp14CandidateTable14longest_windowEv.maxcores
	.weak	_ZNK4padl3ptp14CandidateTable14longest_windowEv.maxcores
	.set	_ZNK4padl3ptp14CandidateTable14longest_windowEv.maxcores,1
	.globl	_ZNK4padl3ptp14CandidateTable14longest_windowEv.maxtimers
	.weak	_ZNK4padl3ptp14CandidateTable14longest_windowEv.maxtimers
	.set	_ZNK4padl3ptp14CandidateTable14longest_windowEv.maxtimers,0
	.globl	_ZNK4padl3ptp14CandidateTable14longest_windowEv.maxchanends
	.weak	_ZNK4padl3ptp14CandidateTable14longest_windowEv.maxchanends
	.set	_ZNK4padl3ptp14CandidateTable14longest_windowEv.maxchanends,0
	.globl	_ZNK4padl3ptp14CandidateTable4bestEx.nstackwords
	.weak	_ZNK4padl3ptp14CandidateTable4bestEx.nstackwords
	.set	_ZNK4padl3ptp14CandidateTable4bestEx.nstackwords,((_ZNK4padl3ptp10MasterRankssERKS1_.nstackwords) + 12)
	.globl	_ZNK4padl3ptp14CandidateTable4bestEx.maxcores
	.weak	_ZNK4padl3ptp14CandidateTable4bestEx.maxcores
	.set	_ZNK4padl3ptp14CandidateTable4bestEx.maxcores,_ZNK4padl3ptp10MasterRankssERKS1_.maxcores $M 1
	.globl	_ZNK4padl3ptp14CandidateTable4bestEx.maxtimers
	.weak	_ZNK4padl3ptp14CandidateTable4bestEx.maxtimers
	.set	_ZNK4padl3ptp14CandidateTable4bestEx.maxtimers,_ZNK4padl3ptp10MasterRankssERKS1_.maxtimers $M 0
	.globl	_ZNK4padl3ptp14CandidateTable4bestEx.maxchanends
	.weak	_ZNK4padl3ptp14CandidateTable4bestEx.maxchanends
	.set	_ZNK4padl3ptp14CandidateTable4bestEx.maxchanends,_ZNK4padl3ptp10MasterRankssERKS1_.maxchanends $M 0
	.globl	_ZNSt3__16ranges6__find13__find_unwrapB8nn200100IPN4padl3ptp9CandidateES6_iMS5_hEET_S8_T0_RKT1_RT2_.nstackwords
	.weak	_ZNSt3__16ranges6__find13__find_unwrapB8nn200100IPN4padl3ptp9CandidateES6_iMS5_hEET_S8_T0_RKT1_RT2_.nstackwords
	.set	_ZNSt3__16ranges6__find13__find_unwrapB8nn200100IPN4padl3ptp9CandidateES6_iMS5_hEET_S8_T0_RKT1_RT2_.nstackwords,((_ZNSt3__16__findB8nn200100IPN4padl3ptp9CandidateES4_iMS3_hEET_S6_T0_RKT1_RT2_.nstackwords) + 2)
	.globl	_ZNSt3__16ranges6__find13__find_unwrapB8nn200100IPN4padl3ptp9CandidateES6_iMS5_hEET_S8_T0_RKT1_RT2_.maxcores
	.weak	_ZNSt3__16ranges6__find13__find_unwrapB8nn200100IPN4padl3ptp9CandidateES6_iMS5_hEET_S8_T0_RKT1_RT2_.maxcores
	.set	_ZNSt3__16ranges6__find13__find_unwrapB8nn200100IPN4padl3ptp9CandidateES6_iMS5_hEET_S8_T0_RKT1_RT2_.maxcores,_ZNSt3__16__findB8nn200100IPN4padl3ptp9CandidateES4_iMS3_hEET_S6_T0_RKT1_RT2_.maxcores $M 1
	.globl	_ZNSt3__16ranges6__find13__find_unwrapB8nn200100IPN4padl3ptp9CandidateES6_iMS5_hEET_S8_T0_RKT1_RT2_.maxtimers
	.weak	_ZNSt3__16ranges6__find13__find_unwrapB8nn200100IPN4padl3ptp9CandidateES6_iMS5_hEET_S8_T0_RKT1_RT2_.maxtimers
	.set	_ZNSt3__16ranges6__find13__find_unwrapB8nn200100IPN4padl3ptp9CandidateES6_iMS5_hEET_S8_T0_RKT1_RT2_.maxtimers,_ZNSt3__16__findB8nn200100IPN4padl3ptp9CandidateES4_iMS3_hEET_S6_T0_RKT1_RT2_.maxtimers $M 0
	.globl	_ZNSt3__16ranges6__find13__find_unwrapB8nn200100IPN4padl3ptp9CandidateES6_iMS5_hEET_S8_T0_RKT1_RT2_.maxchanends
	.weak	_ZNSt3__16ranges6__find13__find_unwrapB8nn200100IPN4padl3ptp9CandidateES6_iMS5_hEET_S8_T0_RKT1_RT2_.maxchanends
	.set	_ZNSt3__16ranges6__find13__find_unwrapB8nn200100IPN4padl3ptp9CandidateES6_iMS5_hEET_S8_T0_RKT1_RT2_.maxchanends,_ZNSt3__16__findB8nn200100IPN4padl3ptp9CandidateES4_iMS3_hEET_S6_T0_RKT1_RT2_.maxchanends $M 0
	.globl	_ZNSt3__16__findB8nn200100IPN4padl3ptp9CandidateES4_iMS3_hEET_S6_T0_RKT1_RT2_.nstackwords
	.weak	_ZNSt3__16__findB8nn200100IPN4padl3ptp9CandidateES4_iMS3_hEET_S6_T0_RKT1_RT2_.nstackwords
	.set	_ZNSt3__16__findB8nn200100IPN4padl3ptp9CandidateES4_iMS3_hEET_S6_T0_RKT1_RT2_.nstackwords,2
	.globl	_ZNSt3__16__findB8nn200100IPN4padl3ptp9CandidateES4_iMS3_hEET_S6_T0_RKT1_RT2_.maxcores
	.weak	_ZNSt3__16__findB8nn200100IPN4padl3ptp9CandidateES4_iMS3_hEET_S6_T0_RKT1_RT2_.maxcores
	.set	_ZNSt3__16__findB8nn200100IPN4padl3ptp9CandidateES4_iMS3_hEET_S6_T0_RKT1_RT2_.maxcores,1
	.globl	_ZNSt3__16__findB8nn200100IPN4padl3ptp9CandidateES4_iMS3_hEET_S6_T0_RKT1_RT2_.maxtimers
	.weak	_ZNSt3__16__findB8nn200100IPN4padl3ptp9CandidateES4_iMS3_hEET_S6_T0_RKT1_RT2_.maxtimers
	.set	_ZNSt3__16__findB8nn200100IPN4padl3ptp9CandidateES4_iMS3_hEET_S6_T0_RKT1_RT2_.maxtimers,0
	.globl	_ZNSt3__16__findB8nn200100IPN4padl3ptp9CandidateES4_iMS3_hEET_S6_T0_RKT1_RT2_.maxchanends
	.weak	_ZNSt3__16__findB8nn200100IPN4padl3ptp9CandidateES4_iMS3_hEET_S6_T0_RKT1_RT2_.maxchanends
	.set	_ZNSt3__16__findB8nn200100IPN4padl3ptp9CandidateES4_iMS3_hEET_S6_T0_RKT1_RT2_.maxchanends,0
	.globl	_ZNSt3__16ranges18__min_element_implB8nn200100IPN4padl3ptp9CandidateES5_MS4_NS3_10MasterRankEZNKS0_13__max_elementclB8nn200100ITkNS0_13forward_rangeERNS_5arrayIS4_Lj5EEES7_TkNS_26indirect_strict_weak_orderINS_16__projected_implIDTclL_ZNS0_5__cpo5beginEEclsr3stdE7declvalIRT_EEEET0_E6__typeEEENS0_4lessEEENS_7_IfImplIX14borrowed_rangeISG_EEE7_SelectISI_NS0_8danglingEEEOSG_T1_SJ_EUlSS_OSJ_E_EESG_SG_SJ_RT2_RST_.nstackwords
	.weak	_ZNSt3__16ranges18__min_element_implB8nn200100IPN4padl3ptp9CandidateES5_MS4_NS3_10MasterRankEZNKS0_13__max_elementclB8nn200100ITkNS0_13forward_rangeERNS_5arrayIS4_Lj5EEES7_TkNS_26indirect_strict_weak_orderINS_16__projected_implIDTclL_ZNS0_5__cpo5beginEEclsr3stdE7declvalIRT_EEEET0_E6__typeEEENS0_4lessEEENS_7_IfImplIX14borrowed_rangeISG_EEE7_SelectISI_NS0_8danglingEEEOSG_T1_SJ_EUlSS_OSJ_E_EESG_SG_SJ_RT2_RST_.nstackwords
	.set	_ZNSt3__16ranges18__min_element_implB8nn200100IPN4padl3ptp9CandidateES5_MS4_NS3_10MasterRankEZNKS0_13__max_elementclB8nn200100ITkNS0_13forward_rangeERNS_5arrayIS4_Lj5EEES7_TkNS_26indirect_strict_weak_orderINS_16__projected_implIDTclL_ZNS0_5__cpo5beginEEclsr3stdE7declvalIRT_EEEET0_E6__typeEEENS0_4lessEEENS_7_IfImplIX14borrowed_rangeISG_EEE7_SelectISI_NS0_8danglingEEEOSG_T1_SJ_EUlSS_OSJ_E_EESG_SG_SJ_RT2_RST_.nstackwords,((_ZZNKSt3__16ranges13__max_elementclB8nn200100ITkNS0_13forward_rangeERNS_5arrayIN4padl3ptp9CandidateELj5EEEMS6_NS5_10MasterRankETkNS_26indirect_strict_weak_orderINS_16__projected_implIDTclL_ZNS0_5__cpo5beginEEclsr3stdE7declvalIRT_EEEET0_E6__typeEEENS0_4lessEEENS_7_IfImplIX14borrowed_rangeISE_EEE7_SelectISG_NS0_8danglingEEEOSE_T1_SH_ENKUlSQ_OSH_E_clIRS9_SV_EEbSQ_SS_.nstackwords) + 8)
	.globl	_ZNSt3__16ranges18__min_element_implB8nn200100IPN4padl3ptp9CandidateES5_MS4_NS3_10MasterRankEZNKS0_13__max_elementclB8nn200100ITkNS0_13forward_rangeERNS_5arrayIS4_Lj5EEES7_TkNS_26indirect_strict_weak_orderINS_16__projected_implIDTclL_ZNS0_5__cpo5beginEEclsr3stdE7declvalIRT_EEEET0_E6__typeEEENS0_4lessEEENS_7_IfImplIX14borrowed_rangeISG_EEE7_SelectISI_NS0_8danglingEEEOSG_T1_SJ_EUlSS_OSJ_E_EESG_SG_SJ_RT2_RST_.maxcores
	.weak	_ZNSt3__16ranges18__min_element_implB8nn200100IPN4padl3ptp9CandidateES5_MS4_NS3_10MasterRankEZNKS0_13__max_elementclB8nn200100ITkNS0_13forward_rangeERNS_5arrayIS4_Lj5EEES7_TkNS_26indirect_strict_weak_orderINS_16__projected_implIDTclL_ZNS0_5__cpo5beginEEclsr3stdE7declvalIRT_EEEET0_E6__typeEEENS0_4lessEEENS_7_IfImplIX14borrowed_rangeISG_EEE7_SelectISI_NS0_8danglingEEEOSG_T1_SJ_EUlSS_OSJ_E_EESG_SG_SJ_RT2_RST_.maxcores
	.set	_ZNSt3__16ranges18__min_element_implB8nn200100IPN4padl3ptp9CandidateES5_MS4_NS3_10MasterRankEZNKS0_13__max_elementclB8nn200100ITkNS0_13forward_rangeERNS_5arrayIS4_Lj5EEES7_TkNS_26indirect_strict_weak_orderINS_16__projected_implIDTclL_ZNS0_5__cpo5beginEEclsr3stdE7declvalIRT_EEEET0_E6__typeEEENS0_4lessEEENS_7_IfImplIX14borrowed_rangeISG_EEE7_SelectISI_NS0_8danglingEEEOSG_T1_SJ_EUlSS_OSJ_E_EESG_SG_SJ_RT2_RST_.maxcores,_ZZNKSt3__16ranges13__max_elementclB8nn200100ITkNS0_13forward_rangeERNS_5arrayIN4padl3ptp9CandidateELj5EEEMS6_NS5_10MasterRankETkNS_26indirect_strict_weak_orderINS_16__projected_implIDTclL_ZNS0_5__cpo5beginEEclsr3stdE7declvalIRT_EEEET0_E6__typeEEENS0_4lessEEENS_7_IfImplIX14borrowed_rangeISE_EEE7_SelectISG_NS0_8danglingEEEOSE_T1_SH_ENKUlSQ_OSH_E_clIRS9_SV_EEbSQ_SS_.maxcores $M 1
	.globl	_ZNSt3__16ranges18__min_element_implB8nn200100IPN4padl3ptp9CandidateES5_MS4_NS3_10MasterRankEZNKS0_13__max_elementclB8nn200100ITkNS0_13forward_rangeERNS_5arrayIS4_Lj5EEES7_TkNS_26indirect_strict_weak_orderINS_16__projected_implIDTclL_ZNS0_5__cpo5beginEEclsr3stdE7declvalIRT_EEEET0_E6__typeEEENS0_4lessEEENS_7_IfImplIX14borrowed_rangeISG_EEE7_SelectISI_NS0_8danglingEEEOSG_T1_SJ_EUlSS_OSJ_E_EESG_SG_SJ_RT2_RST_.maxtimers
	.weak	_ZNSt3__16ranges18__min_element_implB8nn200100IPN4padl3ptp9CandidateES5_MS4_NS3_10MasterRankEZNKS0_13__max_elementclB8nn200100ITkNS0_13forward_rangeERNS_5arrayIS4_Lj5EEES7_TkNS_26indirect_strict_weak_orderINS_16__projected_implIDTclL_ZNS0_5__cpo5beginEEclsr3stdE7declvalIRT_EEEET0_E6__typeEEENS0_4lessEEENS_7_IfImplIX14borrowed_rangeISG_EEE7_SelectISI_NS0_8danglingEEEOSG_T1_SJ_EUlSS_OSJ_E_EESG_SG_SJ_RT2_RST_.maxtimers
	.set	_ZNSt3__16ranges18__min_element_implB8nn200100IPN4padl3ptp9CandidateES5_MS4_NS3_10MasterRankEZNKS0_13__max_elementclB8nn200100ITkNS0_13forward_rangeERNS_5arrayIS4_Lj5EEES7_TkNS_26indirect_strict_weak_orderINS_16__projected_implIDTclL_ZNS0_5__cpo5beginEEclsr3stdE7declvalIRT_EEEET0_E6__typeEEENS0_4lessEEENS_7_IfImplIX14borrowed_rangeISG_EEE7_SelectISI_NS0_8danglingEEEOSG_T1_SJ_EUlSS_OSJ_E_EESG_SG_SJ_RT2_RST_.maxtimers,_ZZNKSt3__16ranges13__max_elementclB8nn200100ITkNS0_13forward_rangeERNS_5arrayIN4padl3ptp9CandidateELj5EEEMS6_NS5_10MasterRankETkNS_26indirect_strict_weak_orderINS_16__projected_implIDTclL_ZNS0_5__cpo5beginEEclsr3stdE7declvalIRT_EEEET0_E6__typeEEENS0_4lessEEENS_7_IfImplIX14borrowed_rangeISE_EEE7_SelectISG_NS0_8danglingEEEOSE_T1_SH_ENKUlSQ_OSH_E_clIRS9_SV_EEbSQ_SS_.maxtimers $M 0
	.globl	_ZNSt3__16ranges18__min_element_implB8nn200100IPN4padl3ptp9CandidateES5_MS4_NS3_10MasterRankEZNKS0_13__max_elementclB8nn200100ITkNS0_13forward_rangeERNS_5arrayIS4_Lj5EEES7_TkNS_26indirect_strict_weak_orderINS_16__projected_implIDTclL_ZNS0_5__cpo5beginEEclsr3stdE7declvalIRT_EEEET0_E6__typeEEENS0_4lessEEENS_7_IfImplIX14borrowed_rangeISG_EEE7_SelectISI_NS0_8danglingEEEOSG_T1_SJ_EUlSS_OSJ_E_EESG_SG_SJ_RT2_RST_.maxchanends
	.weak	_ZNSt3__16ranges18__min_element_implB8nn200100IPN4padl3ptp9CandidateES5_MS4_NS3_10MasterRankEZNKS0_13__max_elementclB8nn200100ITkNS0_13forward_rangeERNS_5arrayIS4_Lj5EEES7_TkNS_26indirect_strict_weak_orderINS_16__projected_implIDTclL_ZNS0_5__cpo5beginEEclsr3stdE7declvalIRT_EEEET0_E6__typeEEENS0_4lessEEENS_7_IfImplIX14borrowed_rangeISG_EEE7_SelectISI_NS0_8danglingEEEOSG_T1_SJ_EUlSS_OSJ_E_EESG_SG_SJ_RT2_RST_.maxchanends
	.set	_ZNSt3__16ranges18__min_element_implB8nn200100IPN4padl3ptp9CandidateES5_MS4_NS3_10MasterRankEZNKS0_13__max_elementclB8nn200100ITkNS0_13forward_rangeERNS_5arrayIS4_Lj5EEES7_TkNS_26indirect_strict_weak_orderINS_16__projected_implIDTclL_ZNS0_5__cpo5beginEEclsr3stdE7declvalIRT_EEEET0_E6__typeEEENS0_4lessEEENS_7_IfImplIX14borrowed_rangeISG_EEE7_SelectISI_NS0_8danglingEEEOSG_T1_SJ_EUlSS_OSJ_E_EESG_SG_SJ_RT2_RST_.maxchanends,_ZZNKSt3__16ranges13__max_elementclB8nn200100ITkNS0_13forward_rangeERNS_5arrayIN4padl3ptp9CandidateELj5EEEMS6_NS5_10MasterRankETkNS_26indirect_strict_weak_orderINS_16__projected_implIDTclL_ZNS0_5__cpo5beginEEclsr3stdE7declvalIRT_EEEET0_E6__typeEEENS0_4lessEEENS_7_IfImplIX14borrowed_rangeISE_EEE7_SelectISG_NS0_8danglingEEEOSE_T1_SH_ENKUlSQ_OSH_E_clIRS9_SV_EEbSQ_SS_.maxchanends $M 0
	.globl	_ZZNKSt3__16ranges13__max_elementclB8nn200100ITkNS0_13forward_rangeERNS_5arrayIN4padl3ptp9CandidateELj5EEEMS6_NS5_10MasterRankETkNS_26indirect_strict_weak_orderINS_16__projected_implIDTclL_ZNS0_5__cpo5beginEEclsr3stdE7declvalIRT_EEEET0_E6__typeEEENS0_4lessEEENS_7_IfImplIX14borrowed_rangeISE_EEE7_SelectISG_NS0_8danglingEEEOSE_T1_SH_ENKUlSQ_OSH_E_clIRS9_SV_EEbSQ_SS_.nstackwords
	.weak	_ZZNKSt3__16ranges13__max_elementclB8nn200100ITkNS0_13forward_rangeERNS_5arrayIN4padl3ptp9CandidateELj5EEEMS6_NS5_10MasterRankETkNS_26indirect_strict_weak_orderINS_16__projected_implIDTclL_ZNS0_5__cpo5beginEEclsr3stdE7declvalIRT_EEEET0_E6__typeEEENS0_4lessEEENS_7_IfImplIX14borrowed_rangeISE_EEE7_SelectISG_NS0_8danglingEEEOSE_T1_SH_ENKUlSQ_OSH_E_clIRS9_SV_EEbSQ_SS_.nstackwords
	.set	_ZZNKSt3__16ranges13__max_elementclB8nn200100ITkNS0_13forward_rangeERNS_5arrayIN4padl3ptp9CandidateELj5EEEMS6_NS5_10MasterRankETkNS_26indirect_strict_weak_orderINS_16__projected_implIDTclL_ZNS0_5__cpo5beginEEclsr3stdE7declvalIRT_EEEET0_E6__typeEEENS0_4lessEEENS_7_IfImplIX14borrowed_rangeISE_EEE7_SelectISG_NS0_8danglingEEEOSE_T1_SH_ENKUlSQ_OSH_E_clIRS9_SV_EEbSQ_SS_.nstackwords,((_ZNKSt3__16ranges4lessclB8nn200100IRN4padl3ptp10MasterRankES6_Q20totally_ordered_withIT_T0_EEEbOS7_OS8_.nstackwords) + 2)
	.globl	_ZZNKSt3__16ranges13__max_elementclB8nn200100ITkNS0_13forward_rangeERNS_5arrayIN4padl3ptp9CandidateELj5EEEMS6_NS5_10MasterRankETkNS_26indirect_strict_weak_orderINS_16__projected_implIDTclL_ZNS0_5__cpo5beginEEclsr3stdE7declvalIRT_EEEET0_E6__typeEEENS0_4lessEEENS_7_IfImplIX14borrowed_rangeISE_EEE7_SelectISG_NS0_8danglingEEEOSE_T1_SH_ENKUlSQ_OSH_E_clIRS9_SV_EEbSQ_SS_.maxcores
	.weak	_ZZNKSt3__16ranges13__max_elementclB8nn200100ITkNS0_13forward_rangeERNS_5arrayIN4padl3ptp9CandidateELj5EEEMS6_NS5_10MasterRankETkNS_26indirect_strict_weak_orderINS_16__projected_implIDTclL_ZNS0_5__cpo5beginEEclsr3stdE7declvalIRT_EEEET0_E6__typeEEENS0_4lessEEENS_7_IfImplIX14borrowed_rangeISE_EEE7_SelectISG_NS0_8danglingEEEOSE_T1_SH_ENKUlSQ_OSH_E_clIRS9_SV_EEbSQ_SS_.maxcores
	.set	_ZZNKSt3__16ranges13__max_elementclB8nn200100ITkNS0_13forward_rangeERNS_5arrayIN4padl3ptp9CandidateELj5EEEMS6_NS5_10MasterRankETkNS_26indirect_strict_weak_orderINS_16__projected_implIDTclL_ZNS0_5__cpo5beginEEclsr3stdE7declvalIRT_EEEET0_E6__typeEEENS0_4lessEEENS_7_IfImplIX14borrowed_rangeISE_EEE7_SelectISG_NS0_8danglingEEEOSE_T1_SH_ENKUlSQ_OSH_E_clIRS9_SV_EEbSQ_SS_.maxcores,_ZNKSt3__16ranges4lessclB8nn200100IRN4padl3ptp10MasterRankES6_Q20totally_ordered_withIT_T0_EEEbOS7_OS8_.maxcores $M 1
	.globl	_ZZNKSt3__16ranges13__max_elementclB8nn200100ITkNS0_13forward_rangeERNS_5arrayIN4padl3ptp9CandidateELj5EEEMS6_NS5_10MasterRankETkNS_26indirect_strict_weak_orderINS_16__projected_implIDTclL_ZNS0_5__cpo5beginEEclsr3stdE7declvalIRT_EEEET0_E6__typeEEENS0_4lessEEENS_7_IfImplIX14borrowed_rangeISE_EEE7_SelectISG_NS0_8danglingEEEOSE_T1_SH_ENKUlSQ_OSH_E_clIRS9_SV_EEbSQ_SS_.maxtimers
	.weak	_ZZNKSt3__16ranges13__max_elementclB8nn200100ITkNS0_13forward_rangeERNS_5arrayIN4padl3ptp9CandidateELj5EEEMS6_NS5_10MasterRankETkNS_26indirect_strict_weak_orderINS_16__projected_implIDTclL_ZNS0_5__cpo5beginEEclsr3stdE7declvalIRT_EEEET0_E6__typeEEENS0_4lessEEENS_7_IfImplIX14borrowed_rangeISE_EEE7_SelectISG_NS0_8danglingEEEOSE_T1_SH_ENKUlSQ_OSH_E_clIRS9_SV_EEbSQ_SS_.maxtimers
	.set	_ZZNKSt3__16ranges13__max_elementclB8nn200100ITkNS0_13forward_rangeERNS_5arrayIN4padl3ptp9CandidateELj5EEEMS6_NS5_10MasterRankETkNS_26indirect_strict_weak_orderINS_16__projected_implIDTclL_ZNS0_5__cpo5beginEEclsr3stdE7declvalIRT_EEEET0_E6__typeEEENS0_4lessEEENS_7_IfImplIX14borrowed_rangeISE_EEE7_SelectISG_NS0_8danglingEEEOSE_T1_SH_ENKUlSQ_OSH_E_clIRS9_SV_EEbSQ_SS_.maxtimers,_ZNKSt3__16ranges4lessclB8nn200100IRN4padl3ptp10MasterRankES6_Q20totally_ordered_withIT_T0_EEEbOS7_OS8_.maxtimers $M 0
	.globl	_ZZNKSt3__16ranges13__max_elementclB8nn200100ITkNS0_13forward_rangeERNS_5arrayIN4padl3ptp9CandidateELj5EEEMS6_NS5_10MasterRankETkNS_26indirect_strict_weak_orderINS_16__projected_implIDTclL_ZNS0_5__cpo5beginEEclsr3stdE7declvalIRT_EEEET0_E6__typeEEENS0_4lessEEENS_7_IfImplIX14borrowed_rangeISE_EEE7_SelectISG_NS0_8danglingEEEOSE_T1_SH_ENKUlSQ_OSH_E_clIRS9_SV_EEbSQ_SS_.maxchanends
	.weak	_ZZNKSt3__16ranges13__max_elementclB8nn200100ITkNS0_13forward_rangeERNS_5arrayIN4padl3ptp9CandidateELj5EEEMS6_NS5_10MasterRankETkNS_26indirect_strict_weak_orderINS_16__projected_implIDTclL_ZNS0_5__cpo5beginEEclsr3stdE7declvalIRT_EEEET0_E6__typeEEENS0_4lessEEENS_7_IfImplIX14borrowed_rangeISE_EEE7_SelectISG_NS0_8danglingEEEOSE_T1_SH_ENKUlSQ_OSH_E_clIRS9_SV_EEbSQ_SS_.maxchanends
	.set	_ZZNKSt3__16ranges13__max_elementclB8nn200100ITkNS0_13forward_rangeERNS_5arrayIN4padl3ptp9CandidateELj5EEEMS6_NS5_10MasterRankETkNS_26indirect_strict_weak_orderINS_16__projected_implIDTclL_ZNS0_5__cpo5beginEEclsr3stdE7declvalIRT_EEEET0_E6__typeEEENS0_4lessEEENS_7_IfImplIX14borrowed_rangeISE_EEE7_SelectISG_NS0_8danglingEEEOSE_T1_SH_ENKUlSQ_OSH_E_clIRS9_SV_EEbSQ_SS_.maxchanends,_ZNKSt3__16ranges4lessclB8nn200100IRN4padl3ptp10MasterRankES6_Q20totally_ordered_withIT_T0_EEEbOS7_OS8_.maxchanends $M 0
	.globl	_ZNKSt3__16ranges4lessclB8nn200100IRN4padl3ptp10MasterRankES6_Q20totally_ordered_withIT_T0_EEEbOS7_OS8_.nstackwords
	.weak	_ZNKSt3__16ranges4lessclB8nn200100IRN4padl3ptp10MasterRankES6_Q20totally_ordered_withIT_T0_EEEbOS7_OS8_.nstackwords
	.set	_ZNKSt3__16ranges4lessclB8nn200100IRN4padl3ptp10MasterRankES6_Q20totally_ordered_withIT_T0_EEEbOS7_OS8_.nstackwords,((_ZNK4padl3ptp10MasterRankssERKS1_.nstackwords) + 4)
	.globl	_ZNKSt3__16ranges4lessclB8nn200100IRN4padl3ptp10MasterRankES6_Q20totally_ordered_withIT_T0_EEEbOS7_OS8_.maxcores
	.weak	_ZNKSt3__16ranges4lessclB8nn200100IRN4padl3ptp10MasterRankES6_Q20totally_ordered_withIT_T0_EEEbOS7_OS8_.maxcores
	.set	_ZNKSt3__16ranges4lessclB8nn200100IRN4padl3ptp10MasterRankES6_Q20totally_ordered_withIT_T0_EEEbOS7_OS8_.maxcores,_ZNK4padl3ptp10MasterRankssERKS1_.maxcores $M 1
	.globl	_ZNKSt3__16ranges4lessclB8nn200100IRN4padl3ptp10MasterRankES6_Q20totally_ordered_withIT_T0_EEEbOS7_OS8_.maxtimers
	.weak	_ZNKSt3__16ranges4lessclB8nn200100IRN4padl3ptp10MasterRankES6_Q20totally_ordered_withIT_T0_EEEbOS7_OS8_.maxtimers
	.set	_ZNKSt3__16ranges4lessclB8nn200100IRN4padl3ptp10MasterRankES6_Q20totally_ordered_withIT_T0_EEEbOS7_OS8_.maxtimers,_ZNK4padl3ptp10MasterRankssERKS1_.maxtimers $M 0
	.globl	_ZNKSt3__16ranges4lessclB8nn200100IRN4padl3ptp10MasterRankES6_Q20totally_ordered_withIT_T0_EEEbOS7_OS8_.maxchanends
	.weak	_ZNKSt3__16ranges4lessclB8nn200100IRN4padl3ptp10MasterRankES6_Q20totally_ordered_withIT_T0_EEEbOS7_OS8_.maxchanends
	.set	_ZNKSt3__16ranges4lessclB8nn200100IRN4padl3ptp10MasterRankES6_Q20totally_ordered_withIT_T0_EEEbOS7_OS8_.maxchanends,_ZNK4padl3ptp10MasterRankssERKS1_.maxchanends $M 0
