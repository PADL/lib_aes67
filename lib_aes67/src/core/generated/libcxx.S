	.issue_mode single
	.file	"libcxx.cpp"
	.text
	.weak	_Znwj
	.p2align	1
	.type	_Znwj,@function
	.cc_top _Znwj.function,_Znwj
	.p2align 2
_Znwj:
	ENTSP_lu6 2
	mkmsk r1, 1
	lsu r2, r1, r0
	bt r2, .LBB0_2
	mov r0, r1
.LBB0_2:
	bl malloc
	bf r0, .LBB0_4
	retsp 2
.LBB0_4:
	bl abort
	.cc_bottom _Znwj.function
.Lfunc_end0:
	.size	_Znwj, .Lfunc_end0-_Znwj

	.weak	_ZnwjRKSt9nothrow_t
	.p2align	1
	.type	_ZnwjRKSt9nothrow_t,@function
	.cc_top _ZnwjRKSt9nothrow_t.function,_ZnwjRKSt9nothrow_t
	.p2align 2
_ZnwjRKSt9nothrow_t:
	ENTSP_lu6 2
	mkmsk r1, 1
	lsu r2, r1, r0
	bt r2, .LBB1_2
	mov r0, r1
.LBB1_2:
	bl malloc
	retsp 2
	.cc_bottom _ZnwjRKSt9nothrow_t.function
.Lfunc_end1:
	.size	_ZnwjRKSt9nothrow_t, .Lfunc_end1-_ZnwjRKSt9nothrow_t

	.weak	_ZdlPv
	.p2align	1
	.type	_ZdlPv,@function
	.cc_top _ZdlPv.function,_ZdlPv
	.p2align 2
_ZdlPv:
	ENTSP_lu6 2
	bl free
	retsp 2
	.cc_bottom _ZdlPv.function
.Lfunc_end2:
	.size	_ZdlPv, .Lfunc_end2-_ZdlPv

	.weak	_ZdlPvj
	.p2align	1
	.type	_ZdlPvj,@function
	.cc_top _ZdlPvj.function,_ZdlPvj
	.p2align 2
_ZdlPvj:
	ENTSP_lu6 2
	bl free
	retsp 2
	.cc_bottom _ZdlPvj.function
.Lfunc_end3:
	.size	_ZdlPvj, .Lfunc_end3-_ZdlPvj

	.weak	_ZNSt3__112basic_stringIcNS_11char_traitsIcEENS_9allocatorIcEEEC2ERKS5_
	.p2align	1
	.type	_ZNSt3__112basic_stringIcNS_11char_traitsIcEENS_9allocatorIcEEEC2ERKS5_,@function
	.cc_top _ZNSt3__112basic_stringIcNS_11char_traitsIcEENS_9allocatorIcEEEC2ERKS5_.function,_ZNSt3__112basic_stringIcNS_11char_traitsIcEENS_9allocatorIcEEEC2ERKS5_
	.p2align 2
_ZNSt3__112basic_stringIcNS_11char_traitsIcEENS_9allocatorIcEEEC2ERKS5_:
	ENTSP_lu6 2
	ldc r2, 0
	ld8u r2, r1[r2]
	zext r2, 1
	bt r2, .LBB4_2
	ldc r2, 12
	bl __memcpy_4
	retsp 2
.LBB4_2:
	ldw r3, r1[2]
	ldw r2, r1[1]
	mov r1, r3
	bl _ZNSt3__112basic_stringIcNS_11char_traitsIcEENS_9allocatorIcEEE25__init_copy_ctor_externalEPKcj
	retsp 2
	.cc_bottom _ZNSt3__112basic_stringIcNS_11char_traitsIcEENS_9allocatorIcEEEC2ERKS5_.function
.Lfunc_end4:
	.size	_ZNSt3__112basic_stringIcNS_11char_traitsIcEENS_9allocatorIcEEEC2ERKS5_, .Lfunc_end4-_ZNSt3__112basic_stringIcNS_11char_traitsIcEENS_9allocatorIcEEEC2ERKS5_

	.section	.cp.rodata.cst4,"aMc",@progbits,4
	.p2align	2
.LCPI5_0:
	.long	4294967288
	.text
	.weak	_ZNSt3__112basic_stringIcNS_11char_traitsIcEENS_9allocatorIcEEE25__init_copy_ctor_externalEPKcj
	.p2align	1
	.type	_ZNSt3__112basic_stringIcNS_11char_traitsIcEENS_9allocatorIcEEE25__init_copy_ctor_externalEPKcj,@function
	.cc_top _ZNSt3__112basic_stringIcNS_11char_traitsIcEENS_9allocatorIcEEE25__init_copy_ctor_externalEPKcj.function,_ZNSt3__112basic_stringIcNS_11char_traitsIcEENS_9allocatorIcEEE25__init_copy_ctor_externalEPKcj
	.p2align 2
_ZNSt3__112basic_stringIcNS_11char_traitsIcEENS_9allocatorIcEEE25__init_copy_ctor_externalEPKcj:
	ENTSP_lu6 6
	stw r4, sp[4]
	stw r5, sp[3]
	stw r6, sp[2]
	stw r7, sp[1]
	mov r5, r2
	mov r4, r1
	mov r6, r0
	ldc r0, 10
	lsu r0, r0, r5
	bt r0, .LBB5_2
	add r0, r6, 1
	shl r1, r5, 1
	ldc r2, 0
	st8 r1, r6[r2]
	bu .LBB5_4
.LBB5_2:
	ldw r0, cp[.LCPI5_0]
	lsu r0, r5, r0
	bf r0, .LBB5_5
	mkmsk r0, 3
	or r7, r5, r0
	add r0, r7, 1
	bl _Znwj
	stw r0, r6[2]
	add r1, r7, 2
	stw r1, r6[0]
	stw r5, r6[1]
.LBB5_4:
	add r2, r5, 1
	mov r1, r4
	bl memmove
	ldw r7, sp[1]
	ldw r6, sp[2]
	ldw r5, sp[3]
	ldw r4, sp[4]
	retsp 6
.LBB5_5:
	bl _ZNSt3__112basic_stringIcNS_11char_traitsIcEENS_9allocatorIcEEE20__throw_length_errorB8nn200100Ev
	.cc_bottom _ZNSt3__112basic_stringIcNS_11char_traitsIcEENS_9allocatorIcEEE25__init_copy_ctor_externalEPKcj.function
.Lfunc_end5:
	.size	_ZNSt3__112basic_stringIcNS_11char_traitsIcEENS_9allocatorIcEEE25__init_copy_ctor_externalEPKcj, .Lfunc_end5-_ZNSt3__112basic_stringIcNS_11char_traitsIcEENS_9allocatorIcEEE25__init_copy_ctor_externalEPKcj

	.section	.cp.rodata.cst4,"aMc",@progbits,4
	.p2align	2
.LCPI6_0:
	.long	4294967294
	.text
	.weak	_ZNSt3__112basic_stringIcNS_11char_traitsIcEENS_9allocatorIcEEED2Ev
	.p2align	1
	.type	_ZNSt3__112basic_stringIcNS_11char_traitsIcEENS_9allocatorIcEEED2Ev,@function
	.cc_top _ZNSt3__112basic_stringIcNS_11char_traitsIcEENS_9allocatorIcEEED2Ev.function,_ZNSt3__112basic_stringIcNS_11char_traitsIcEENS_9allocatorIcEEED2Ev
	.p2align 2
_ZNSt3__112basic_stringIcNS_11char_traitsIcEENS_9allocatorIcEEED2Ev:
	ENTSP_lu6 2
	ldc r1, 0
	ld8u r1, r0[r1]
	zext r1, 1
	bf r1, .LBB6_2
	ldw r2, r0[2]
	ldw r0, r0[0]
	ldw r1, cp[.LCPI6_0]
	and r1, r0, r1
	mov r0, r2
	bl _ZdlPvj
.LBB6_2:
	retsp 2
	.cc_bottom _ZNSt3__112basic_stringIcNS_11char_traitsIcEENS_9allocatorIcEEED2Ev.function
.Lfunc_end6:
	.size	_ZNSt3__112basic_stringIcNS_11char_traitsIcEENS_9allocatorIcEEED2Ev, .Lfunc_end6-_ZNSt3__112basic_stringIcNS_11char_traitsIcEENS_9allocatorIcEEED2Ev

	.weak	_ZNSt3__112basic_stringIcNS_11char_traitsIcEENS_9allocatorIcEEEaSERKS5_
	.p2align	1
	.type	_ZNSt3__112basic_stringIcNS_11char_traitsIcEENS_9allocatorIcEEEaSERKS5_,@function
	.cc_top _ZNSt3__112basic_stringIcNS_11char_traitsIcEENS_9allocatorIcEEEaSERKS5_.function,_ZNSt3__112basic_stringIcNS_11char_traitsIcEENS_9allocatorIcEEEaSERKS5_
	.p2align 2
_ZNSt3__112basic_stringIcNS_11char_traitsIcEENS_9allocatorIcEEEaSERKS5_:
	ENTSP_lu6 2
	stw r4, sp[1]
	mov r4, r0
	eq r0, r4, r1
	bt r0, .LBB7_13
	ldc r0, 0
	ld8u r3, r4[r0]
	zext r3, 1
	ld8u r0, r1[r0]
	mov r2, r0
	zext r2, 1
	bt r3, .LBB7_5
	bt r2, .LBB7_4
	ldc r2, 12
	mov r0, r4
	bl __memcpy_4
	bu .LBB7_13
.LBB7_5:
	bt r2, .LBB7_6
	add r3, r1, 1
	bf r2, .LBB7_10
.LBB7_9:
	ldw r2, r1[1]
	bu .LBB7_11
.LBB7_4:
	ldw r3, r1[2]
	ldw r2, r1[1]
	mov r0, r4
	mov r1, r3
	bl _ZNSt3__112basic_stringIcNS_11char_traitsIcEENS_9allocatorIcEEE17__assign_no_aliasILb1EEERS5_PKcj
	bu .LBB7_12
.LBB7_6:
	ldw r3, r1[2]
	bt r2, .LBB7_9
.LBB7_10:
	shr r2, r0, 1
.LBB7_11:
	mov r0, r4
	mov r1, r3
	bl _ZNSt3__112basic_stringIcNS_11char_traitsIcEENS_9allocatorIcEEE17__assign_no_aliasILb0EEERS5_PKcj
.LBB7_12:
	mov r4, r0
.LBB7_13:
	mov r0, r4
	ldw r4, sp[1]
	retsp 2
	.cc_bottom _ZNSt3__112basic_stringIcNS_11char_traitsIcEENS_9allocatorIcEEEaSERKS5_.function
.Lfunc_end7:
	.size	_ZNSt3__112basic_stringIcNS_11char_traitsIcEENS_9allocatorIcEEEaSERKS5_, .Lfunc_end7-_ZNSt3__112basic_stringIcNS_11char_traitsIcEENS_9allocatorIcEEEaSERKS5_

	.weak	_ZNSt3__112basic_stringIcNS_11char_traitsIcEENS_9allocatorIcEEE17__assign_no_aliasILb1EEERS5_PKcj
	.p2align	1
	.type	_ZNSt3__112basic_stringIcNS_11char_traitsIcEENS_9allocatorIcEEE17__assign_no_aliasILb1EEERS5_PKcj,@function
	.cc_top _ZNSt3__112basic_stringIcNS_11char_traitsIcEENS_9allocatorIcEEE17__assign_no_aliasILb1EEERS5_PKcj.function,_ZNSt3__112basic_stringIcNS_11char_traitsIcEENS_9allocatorIcEEE17__assign_no_aliasILb1EEERS5_PKcj
	.p2align 2
_ZNSt3__112basic_stringIcNS_11char_traitsIcEENS_9allocatorIcEEE17__assign_no_aliasILb1EEERS5_PKcj:
	ENTSP_lu6 10
	stw r4, sp[8]
	stw r5, sp[7]
	stw r6, sp[6]
	stw r7, sp[5]
	mov r5, r2
	mov r4, r0
	ldc r0, 10
	lsu r0, r0, r5
	bt r0, .LBB8_4
	add r6, r4, 1
	shl r0, r5, 1
	ldc r7, 0
	st8 r0, r4[r7]
	bf r5, .LBB8_3
	mov r0, r6
	mov r2, r5
	bl memmove
.LBB8_3:
	st8 r7, r6[r5]
	bu .LBB8_5
.LBB8_4:
	ldc r0, 0
	ld8u r2, r4[r0]
	shr r3, r2, 1
	sub r2, r5, 10
	stw r1, sp[4]
	stw r5, sp[3]
	stw r3, sp[2]
	stw r0, sp[1]
	ldc r1, 10
	mov r0, r4
	bl _ZNSt3__112basic_stringIcNS_11char_traitsIcEENS_9allocatorIcEEE21__grow_by_and_replaceEjjjjjjPKc
.LBB8_5:
	mov r0, r4
	ldw r7, sp[5]
	ldw r6, sp[6]
	ldw r5, sp[7]
	ldw r4, sp[8]
	retsp 10
	.cc_bottom _ZNSt3__112basic_stringIcNS_11char_traitsIcEENS_9allocatorIcEEE17__assign_no_aliasILb1EEERS5_PKcj.function
.Lfunc_end8:
	.size	_ZNSt3__112basic_stringIcNS_11char_traitsIcEENS_9allocatorIcEEE17__assign_no_aliasILb1EEERS5_PKcj, .Lfunc_end8-_ZNSt3__112basic_stringIcNS_11char_traitsIcEENS_9allocatorIcEEE17__assign_no_aliasILb1EEERS5_PKcj

	.section	.cp.rodata.cst4,"aMc",@progbits,4
	.p2align	2
.LCPI9_0:
	.long	4294967294
	.text
	.weak	_ZNSt3__112basic_stringIcNS_11char_traitsIcEENS_9allocatorIcEEE17__assign_no_aliasILb0EEERS5_PKcj
	.p2align	1
	.type	_ZNSt3__112basic_stringIcNS_11char_traitsIcEENS_9allocatorIcEEE17__assign_no_aliasILb0EEERS5_PKcj,@function
	.cc_top _ZNSt3__112basic_stringIcNS_11char_traitsIcEENS_9allocatorIcEEE17__assign_no_aliasILb0EEERS5_PKcj.function,_ZNSt3__112basic_stringIcNS_11char_traitsIcEENS_9allocatorIcEEE17__assign_no_aliasILb0EEERS5_PKcj
	.p2align 2
_ZNSt3__112basic_stringIcNS_11char_traitsIcEENS_9allocatorIcEEE17__assign_no_aliasILb0EEERS5_PKcj:
	ENTSP_lu6 8
	stw r4, sp[7]
	stw r5, sp[6]
	stw r6, sp[5]
	mov r5, r2
	mov r4, r0
	ldw r0, r4[0]
	ldw r2, cp[.LCPI9_0]
	and r0, r0, r2
	lsu r2, r5, r0
	bf r2, .LBB9_4
	ldw r6, r4[2]
	stw r5, r4[1]
	bf r5, .LBB9_3
	mov r0, r6
	mov r2, r5
	bl memmove
.LBB9_3:
	ldc r0, 0
	st8 r0, r6[r5]
	bu .LBB9_5
.LBB9_4:
	ldw r3, r4[1]
	sub r11, r0, 1
	sub r0, r5, r0
	add r2, r0, 1
	stw r1, sp[4]
	stw r5, sp[3]
	stw r3, sp[2]
	ldc r0, 0
	stw r0, sp[1]
	mov r0, r4
	mov r1, r11
	bl _ZNSt3__112basic_stringIcNS_11char_traitsIcEENS_9allocatorIcEEE21__grow_by_and_replaceEjjjjjjPKc
.LBB9_5:
	mov r0, r4
	ldw r6, sp[5]
	ldw r5, sp[6]
	ldw r4, sp[7]
	retsp 8
	.cc_bottom _ZNSt3__112basic_stringIcNS_11char_traitsIcEENS_9allocatorIcEEE17__assign_no_aliasILb0EEERS5_PKcj.function
.Lfunc_end9:
	.size	_ZNSt3__112basic_stringIcNS_11char_traitsIcEENS_9allocatorIcEEE17__assign_no_aliasILb0EEERS5_PKcj, .Lfunc_end9-_ZNSt3__112basic_stringIcNS_11char_traitsIcEENS_9allocatorIcEEE17__assign_no_aliasILb0EEERS5_PKcj

	.weak	_ZNSt3__112basic_stringIcNS_11char_traitsIcEENS_9allocatorIcEEE6assignEPKcj
	.p2align	1
	.type	_ZNSt3__112basic_stringIcNS_11char_traitsIcEENS_9allocatorIcEEE6assignEPKcj,@function
	.cc_top _ZNSt3__112basic_stringIcNS_11char_traitsIcEENS_9allocatorIcEEE6assignEPKcj.function,_ZNSt3__112basic_stringIcNS_11char_traitsIcEENS_9allocatorIcEEE6assignEPKcj
	.p2align 2
_ZNSt3__112basic_stringIcNS_11char_traitsIcEENS_9allocatorIcEEE6assignEPKcj:
	ENTSP_lu6 2
	bl _ZNSt3__112basic_stringIcNS_11char_traitsIcEENS_9allocatorIcEEE17__assign_externalEPKcj
	retsp 2
	.cc_bottom _ZNSt3__112basic_stringIcNS_11char_traitsIcEENS_9allocatorIcEEE6assignEPKcj.function
.Lfunc_end10:
	.size	_ZNSt3__112basic_stringIcNS_11char_traitsIcEENS_9allocatorIcEEE6assignEPKcj, .Lfunc_end10-_ZNSt3__112basic_stringIcNS_11char_traitsIcEENS_9allocatorIcEEE6assignEPKcj

	.section	.cp.rodata.cst4,"aMc",@progbits,4
	.p2align	2
.LCPI11_0:
	.long	4294967294
	.text
	.weak	_ZNSt3__112basic_stringIcNS_11char_traitsIcEENS_9allocatorIcEEE17__assign_externalEPKcj
	.p2align	1
	.type	_ZNSt3__112basic_stringIcNS_11char_traitsIcEENS_9allocatorIcEEE17__assign_externalEPKcj,@function
	.cc_top _ZNSt3__112basic_stringIcNS_11char_traitsIcEENS_9allocatorIcEEE17__assign_externalEPKcj.function,_ZNSt3__112basic_stringIcNS_11char_traitsIcEENS_9allocatorIcEEE17__assign_externalEPKcj
	.p2align 2
_ZNSt3__112basic_stringIcNS_11char_traitsIcEENS_9allocatorIcEEE17__assign_externalEPKcj:
	ENTSP_lu6 10
	stw r4, sp[8]
	stw r5, sp[7]
	stw r6, sp[6]
	stw r7, sp[5]
	mov r5, r2
	mov r4, r0
	ldc r7, 0
	ld8u r2, r4[r7]
	zext r2, 1
	ldw r0, r4[0]
	bt r2, .LBB11_1
	ldc r11, 10
	bu .LBB11_3
.LBB11_1:
	ldw r2, cp[.LCPI11_0]
	and r2, r0, r2
	sub r11, r2, 1
.LBB11_3:
	lsu r3, r11, r5
	mov r2, r0
	zext r2, 1
	bf r3, .LBB11_4
	bt r2, .LBB11_14
	shr r3, r0, 1
	zext r3, 7
	bu .LBB11_16
.LBB11_4:
	bt r2, .LBB11_5
	add r6, r4, 1
	bt r5, .LBB11_8
	bu .LBB11_9
.LBB11_14:
	ldw r3, r4[1]
.LBB11_16:
	sub r2, r5, r11
	stw r1, sp[4]
	stw r5, sp[3]
	stw r7, sp[1]
	stw r3, sp[2]
	mov r0, r4
	mov r1, r11
	bl _ZNSt3__112basic_stringIcNS_11char_traitsIcEENS_9allocatorIcEEE21__grow_by_and_replaceEjjjjjjPKc
	bu .LBB11_17
.LBB11_5:
	ldw r6, r4[2]
	bf r5, .LBB11_9
.LBB11_8:
	mov r0, r6
	mov r2, r5
	bl memmove
	ld8u r0, r4[r7]
.LBB11_9:
	zext r0, 1
	bt r0, .LBB11_10
	shl r0, r5, 1
	st8 r0, r4[r7]
	bu .LBB11_12
.LBB11_10:
	stw r5, r4[1]
.LBB11_12:
	st8 r7, r6[r5]
.LBB11_17:
	mov r0, r4
	ldw r7, sp[5]
	ldw r6, sp[6]
	ldw r5, sp[7]
	ldw r4, sp[8]
	retsp 10
	.cc_bottom _ZNSt3__112basic_stringIcNS_11char_traitsIcEENS_9allocatorIcEEE17__assign_externalEPKcj.function
.Lfunc_end11:
	.size	_ZNSt3__112basic_stringIcNS_11char_traitsIcEENS_9allocatorIcEEE17__assign_externalEPKcj, .Lfunc_end11-_ZNSt3__112basic_stringIcNS_11char_traitsIcEENS_9allocatorIcEEE17__assign_externalEPKcj

	.section	.cp.rodata.cst4,"aMc",@progbits,4
	.p2align	2
.LCPI12_0:
	.long	4294967288
	.text
	.weak	_ZNSt3__112basic_stringIcNS_11char_traitsIcEENS_9allocatorIcEEE6__initEPKcj
	.p2align	1
	.type	_ZNSt3__112basic_stringIcNS_11char_traitsIcEENS_9allocatorIcEEE6__initEPKcj,@function
	.cc_top _ZNSt3__112basic_stringIcNS_11char_traitsIcEENS_9allocatorIcEEE6__initEPKcj.function,_ZNSt3__112basic_stringIcNS_11char_traitsIcEENS_9allocatorIcEEE6__initEPKcj
	.p2align 2
_ZNSt3__112basic_stringIcNS_11char_traitsIcEENS_9allocatorIcEEE6__initEPKcj:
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
	ldw r0, cp[.LCPI12_0]
	lsu r0, r4, r0
	bf r0, .LBB12_6
	ldc r0, 11
	lsu r0, r4, r0
	ldc r8, 0
	bf r0, .LBB12_2
	shl r0, r4, 1
	st8 r0, r6[r8]
	add r7, r6, 1
	bt r4, .LBB12_4
	bu .LBB12_5
.LBB12_2:
	mkmsk r0, 3
	or r9, r4, r0
	add r0, r9, 1
	bl _Znwj
	mov r7, r0
	stw r7, r6[2]
	add r0, r9, 2
	stw r0, r6[0]
	stw r4, r6[1]
.LBB12_4:
	mov r0, r7
	mov r1, r5
	mov r2, r4
	bl memmove
.LBB12_5:
	st8 r8, r7[r4]
	ldw r9, sp[1]
	ldw r8, sp[2]
	ldw r7, sp[3]
	ldw r6, sp[4]
	ldw r5, sp[5]
	ldw r4, sp[6]
	retsp 8
.LBB12_6:
	bl _ZNSt3__112basic_stringIcNS_11char_traitsIcEENS_9allocatorIcEEE20__throw_length_errorB8nn200100Ev
	.cc_bottom _ZNSt3__112basic_stringIcNS_11char_traitsIcEENS_9allocatorIcEEE6__initEPKcj.function
.Lfunc_end12:
	.size	_ZNSt3__112basic_stringIcNS_11char_traitsIcEENS_9allocatorIcEEE6__initEPKcj, .Lfunc_end12-_ZNSt3__112basic_stringIcNS_11char_traitsIcEENS_9allocatorIcEEE6__initEPKcj

	.weak	_ZNSt3__112basic_stringIcNS_11char_traitsIcEENS_9allocatorIcEEE20__throw_length_errorB8nn200100Ev
	.p2align	1
	.type	_ZNSt3__112basic_stringIcNS_11char_traitsIcEENS_9allocatorIcEEE20__throw_length_errorB8nn200100Ev,@function
	.cc_top _ZNSt3__112basic_stringIcNS_11char_traitsIcEENS_9allocatorIcEEE20__throw_length_errorB8nn200100Ev.function,_ZNSt3__112basic_stringIcNS_11char_traitsIcEENS_9allocatorIcEEE20__throw_length_errorB8nn200100Ev
	.p2align 2
_ZNSt3__112basic_stringIcNS_11char_traitsIcEENS_9allocatorIcEEE20__throw_length_errorB8nn200100Ev:
	ENTSP_lu6 2
	ldaw r11, cp[.L.str.5]
	mov r0, r11
	bl _ZNSt3__120__throw_length_errorB8nn200100EPKc
	.cc_bottom _ZNSt3__112basic_stringIcNS_11char_traitsIcEENS_9allocatorIcEEE20__throw_length_errorB8nn200100Ev.function
.Lfunc_end13:
	.size	_ZNSt3__112basic_stringIcNS_11char_traitsIcEENS_9allocatorIcEEE20__throw_length_errorB8nn200100Ev, .Lfunc_end13-_ZNSt3__112basic_stringIcNS_11char_traitsIcEENS_9allocatorIcEEE20__throw_length_errorB8nn200100Ev

	.section	.cp.rodata.cst4,"aMc",@progbits,4
	.p2align	2
.LCPI14_0:
	.long	4294967286
.LCPI14_1:
	.long	2147483634
.LCPI14_2:
	.long	4294967287
	.text
	.weak	_ZNSt3__112basic_stringIcNS_11char_traitsIcEENS_9allocatorIcEEE21__grow_by_and_replaceEjjjjjjPKc
	.p2align	1
	.type	_ZNSt3__112basic_stringIcNS_11char_traitsIcEENS_9allocatorIcEEE21__grow_by_and_replaceEjjjjjjPKc,@function
	.cc_top _ZNSt3__112basic_stringIcNS_11char_traitsIcEENS_9allocatorIcEEE21__grow_by_and_replaceEjjjjjjPKc.function,_ZNSt3__112basic_stringIcNS_11char_traitsIcEENS_9allocatorIcEEE21__grow_by_and_replaceEjjjjjjPKc
	.p2align 2
_ZNSt3__112basic_stringIcNS_11char_traitsIcEENS_9allocatorIcEEE21__grow_by_and_replaceEjjjjjjPKc:
	ENTSP_lu6 12
	stw r4, sp[10]
	stw r5, sp[9]
	stw r6, sp[8]
	stw r7, sp[7]
	stw r8, sp[6]
	stw r9, sp[5]
	stw r10, sp[4]
	mov r8, r3
	mov r4, r0
	ldw r0, cp[.LCPI14_0]
	sub r0, r0, r1
	lsu r0, r0, r2
	bt r0, .LBB14_19
	ldc r0, 0
	ld8u r0, r4[r0]
	zext r0, 1
	bt r0, .LBB14_2
	add r5, r4, 1
	bu .LBB14_4
.LBB14_2:
	ldw r5, r4[2]
.LBB14_4:
	ldw r6, sp[13]
	ldw r0, cp[.LCPI14_1]
	lsu r0, r0, r1
	stw r1, sp[3]
	bt r0, .LBB14_5
	add r3, r2, r1
	shl r1, r1, 1
	lsu r2, r1, r3
	bt r2, .LBB14_8
	mov r3, r1
.LBB14_8:
	ldc r0, 11
	lsu r1, r3, r0
	bt r1, .LBB14_10
	mkmsk r1, 3
	or r0, r3, r1
	add r0, r0, 1
	bu .LBB14_10
.LBB14_5:
	ldw r0, cp[.LCPI14_2]
.LBB14_10:
	ldw r10, sp[15]
	stw r0, sp[1]
	bl _Znwj
	mov r7, r0
	bf r6, .LBB14_12
	mov r0, r7
	mov r1, r5
	mov r2, r6
	bl memmove
.LBB14_12:
	stw r5, sp[2]
	ldw r5, sp[14]
	add r9, r7, r6
	bf r10, .LBB14_14
	ldw r1, sp[16]
	mov r0, r9
	mov r2, r10
	bl memcpy
.LBB14_14:
	add r0, r5, r6
	mov r1, r8
	sub r8, r1, r0
	eq r0, r1, r0
	bt r0, .LBB14_16
	add r0, r9, r10
	ldw r1, sp[2]
	add r1, r1, r6
	add r1, r1, r5
	mov r2, r8
	bl memmove
.LBB14_16:
	ldw r0, sp[3]
	add r1, r0, 1
	eq r0, r1, 11
	bt r0, .LBB14_18
	ldw r0, sp[2]
	bl _ZdlPvj
.LBB14_18:
	stw r7, r4[2]
	mkmsk r0, 1
	ldw r1, sp[1]
	or r0, r1, r0
	stw r0, r4[0]
	add r0, r10, r6
	add r0, r0, r8
	stw r0, r4[1]
	ldc r1, 0
	st8 r1, r7[r0]
	ldw r10, sp[4]
	ldw r9, sp[5]
	ldw r8, sp[6]
	ldw r7, sp[7]
	ldw r6, sp[8]
	ldw r5, sp[9]
	ldw r4, sp[10]
	retsp 12
.LBB14_19:
	bl _ZNSt3__112basic_stringIcNS_11char_traitsIcEENS_9allocatorIcEEE20__throw_length_errorB8nn200100Ev
	.cc_bottom _ZNSt3__112basic_stringIcNS_11char_traitsIcEENS_9allocatorIcEEE21__grow_by_and_replaceEjjjjjjPKc.function
.Lfunc_end14:
	.size	_ZNSt3__112basic_stringIcNS_11char_traitsIcEENS_9allocatorIcEEE21__grow_by_and_replaceEjjjjjjPKc, .Lfunc_end14-_ZNSt3__112basic_stringIcNS_11char_traitsIcEENS_9allocatorIcEEE21__grow_by_and_replaceEjjjjjjPKc

	.weak	_ZSt9terminatev
	.p2align	1
	.type	_ZSt9terminatev,@function
	.cc_top _ZSt9terminatev.function,_ZSt9terminatev
	.p2align 2
_ZSt9terminatev:
	ENTSP_lu6 2
	bl abort
	.cc_bottom _ZSt9terminatev.function
.Lfunc_end15:
	.size	_ZSt9terminatev, .Lfunc_end15-_ZSt9terminatev

	.weak	_ZNSt9bad_allocC2Ev
	.p2align	1
	.type	_ZNSt9bad_allocC2Ev,@function
	.cc_top _ZNSt9bad_allocC2Ev.function,_ZNSt9bad_allocC2Ev
	.p2align 2
_ZNSt9bad_allocC2Ev:
	ENTSP_lu6 0
	ldaw r1, dp[_ZTVSt9bad_alloc+8]
	stw r1, r0[0]
	retsp 0
	.cc_bottom _ZNSt9bad_allocC2Ev.function
.Lfunc_end16:
	.size	_ZNSt9bad_allocC2Ev, .Lfunc_end16-_ZNSt9bad_allocC2Ev

	.weak	_ZNSt9bad_allocD2Ev
	.p2align	1
	.type	_ZNSt9bad_allocD2Ev,@function
	.cc_top _ZNSt9bad_allocD2Ev.function,_ZNSt9bad_allocD2Ev
	.p2align 2
_ZNSt9bad_allocD2Ev:
	ENTSP_lu6 2
	bl _ZNSt9exceptionD2Ev
	retsp 2
	.cc_bottom _ZNSt9bad_allocD2Ev.function
.Lfunc_end17:
	.size	_ZNSt9bad_allocD2Ev, .Lfunc_end17-_ZNSt9bad_allocD2Ev

	.weak	_ZNSt9exceptionD2Ev
	.p2align	1
	.type	_ZNSt9exceptionD2Ev,@function
	.cc_top _ZNSt9exceptionD2Ev.function,_ZNSt9exceptionD2Ev
	.p2align 2
_ZNSt9exceptionD2Ev:
	ENTSP_lu6 0
	retsp 0
	.cc_bottom _ZNSt9exceptionD2Ev.function
.Lfunc_end18:
	.size	_ZNSt9exceptionD2Ev, .Lfunc_end18-_ZNSt9exceptionD2Ev

	.weak	_ZNSt9bad_allocD0Ev
	.p2align	1
	.type	_ZNSt9bad_allocD0Ev,@function
	.cc_top _ZNSt9bad_allocD0Ev.function,_ZNSt9bad_allocD0Ev
	.p2align 2
_ZNSt9bad_allocD0Ev:
	ENTSP_lu6 2
	stw r4, sp[1]
	mov r4, r0
	bl _ZNSt9bad_allocD1Ev
	ldc r1, 4
	mov r0, r4
	bl _ZdlPvj
	ldw r4, sp[1]
	retsp 2
	.cc_bottom _ZNSt9bad_allocD0Ev.function
.Lfunc_end19:
	.size	_ZNSt9bad_allocD0Ev, .Lfunc_end19-_ZNSt9bad_allocD0Ev

	.weak	_ZNKSt9bad_alloc4whatEv
	.p2align	1
	.type	_ZNKSt9bad_alloc4whatEv,@function
	.cc_top _ZNKSt9bad_alloc4whatEv.function,_ZNKSt9bad_alloc4whatEv
	.p2align 2
_ZNKSt9bad_alloc4whatEv:
	ENTSP_lu6 0
	ldaw r11, cp[.L.str]
	mov r0, r11
	retsp 0
	.cc_bottom _ZNKSt9bad_alloc4whatEv.function
.Lfunc_end20:
	.size	_ZNKSt9bad_alloc4whatEv, .Lfunc_end20-_ZNKSt9bad_alloc4whatEv

	.weak	_ZNSt9exceptionD0Ev
	.p2align	1
	.type	_ZNSt9exceptionD0Ev,@function
	.cc_top _ZNSt9exceptionD0Ev.function,_ZNSt9exceptionD0Ev
	.p2align 2
_ZNSt9exceptionD0Ev:
	ENTSP_lu6 2
	stw r4, sp[1]
	mov r4, r0
	bl _ZNSt9exceptionD1Ev
	ldc r1, 4
	mov r0, r4
	bl _ZdlPvj
	ldw r4, sp[1]
	retsp 2
	.cc_bottom _ZNSt9exceptionD0Ev.function
.Lfunc_end21:
	.size	_ZNSt9exceptionD0Ev, .Lfunc_end21-_ZNSt9exceptionD0Ev

	.weak	_ZNKSt9exception4whatEv
	.p2align	1
	.type	_ZNKSt9exception4whatEv,@function
	.cc_top _ZNKSt9exception4whatEv.function,_ZNKSt9exception4whatEv
	.p2align 2
_ZNKSt9exception4whatEv:
	ENTSP_lu6 0
	ldaw r11, cp[.L.str.1]
	mov r0, r11
	retsp 0
	.cc_bottom _ZNKSt9exception4whatEv.function
.Lfunc_end22:
	.size	_ZNKSt9exception4whatEv, .Lfunc_end22-_ZNKSt9exception4whatEv

	.weak	_ZNSt3__122__libcpp_verbose_abortEPKcz
	.p2align	1
	.type	_ZNSt3__122__libcpp_verbose_abortEPKcz,@function
	.cc_top _ZNSt3__122__libcpp_verbose_abortEPKcz.function,_ZNSt3__122__libcpp_verbose_abortEPKcz
	.p2align 2
_ZNSt3__122__libcpp_verbose_abortEPKcz:
	ENTSP_lu6 0
	extsp 4
	stw r3, sp[4]
	stw r2, sp[2]
	stw r1, sp[1]
	bl abort
	.cc_bottom _ZNSt3__122__libcpp_verbose_abortEPKcz.function
.Lfunc_end23:
	.size	_ZNSt3__122__libcpp_verbose_abortEPKcz, .Lfunc_end23-_ZNSt3__122__libcpp_verbose_abortEPKcz

	.weak	_ZNSt3__114error_categoryD0Ev
	.p2align	1
	.type	_ZNSt3__114error_categoryD0Ev,@function
	.cc_top _ZNSt3__114error_categoryD0Ev.function,_ZNSt3__114error_categoryD0Ev
	.p2align 2
_ZNSt3__114error_categoryD0Ev:
	ENTSP_lu6 0
	ldc r0, 0
	ecallf r0
	.cc_bottom _ZNSt3__114error_categoryD0Ev.function
.Lfunc_end24:
	.size	_ZNSt3__114error_categoryD0Ev, .Lfunc_end24-_ZNSt3__114error_categoryD0Ev

	.weak	_ZNKSt3__114error_category23default_error_conditionEi
	.p2align	1
	.type	_ZNKSt3__114error_category23default_error_conditionEi,@function
	.cc_top _ZNKSt3__114error_category23default_error_conditionEi.function,_ZNKSt3__114error_category23default_error_conditionEi
	.p2align 2
_ZNKSt3__114error_category23default_error_conditionEi:
	ENTSP_lu6 0
	stw r2, r0[0]
	stw r1, r0[1]
	retsp 0
	.cc_bottom _ZNKSt3__114error_category23default_error_conditionEi.function
.Lfunc_end25:
	.size	_ZNKSt3__114error_category23default_error_conditionEi, .Lfunc_end25-_ZNKSt3__114error_category23default_error_conditionEi

	.weak	_ZNKSt3__114error_category10equivalentEiRKNS_15error_conditionE
	.p2align	1
	.type	_ZNKSt3__114error_category10equivalentEiRKNS_15error_conditionE,@function
	.cc_top _ZNKSt3__114error_category10equivalentEiRKNS_15error_conditionE.function,_ZNKSt3__114error_category10equivalentEiRKNS_15error_conditionE
	.p2align 2
_ZNKSt3__114error_category10equivalentEiRKNS_15error_conditionE:
	ENTSP_lu6 4
	stw r4, sp[3]
	mov r4, r2
	mov r2, r1
	mov r1, r0
	ldw r0, r1[0]
	ldw r3, r0[3]
	ldaw r0, sp[1]
	bla r3
	ldw r0, sp[2]
	ldw r1, r4[1]
	eq r0, r0, r1
	ldw r1, sp[1]
	ldw r2, r4[0]
	eq r1, r1, r2
	and r0, r0, r1
	ldw r4, sp[3]
	retsp 4
	.cc_bottom _ZNKSt3__114error_category10equivalentEiRKNS_15error_conditionE.function
.Lfunc_end26:
	.size	_ZNKSt3__114error_category10equivalentEiRKNS_15error_conditionE, .Lfunc_end26-_ZNKSt3__114error_category10equivalentEiRKNS_15error_conditionE

	.weak	_ZNKSt3__114error_category10equivalentERKNS_10error_codeEi
	.p2align	1
	.type	_ZNKSt3__114error_category10equivalentERKNS_10error_codeEi,@function
	.cc_top _ZNKSt3__114error_category10equivalentERKNS_10error_codeEi.function,_ZNKSt3__114error_category10equivalentERKNS_10error_codeEi
	.p2align 2
_ZNKSt3__114error_category10equivalentERKNS_10error_codeEi:
	ENTSP_lu6 0
	ldw r3, r1[1]
	eq r0, r0, r3
	ldw r1, r1[0]
	eq r1, r1, r2
	and r0, r0, r1
	retsp 0
	.cc_bottom _ZNKSt3__114error_category10equivalentERKNS_10error_codeEi.function
.Lfunc_end27:
	.size	_ZNKSt3__114error_category10equivalentERKNS_10error_codeEi, .Lfunc_end27-_ZNKSt3__114error_category10equivalentERKNS_10error_codeEi

	.weak	_ZNSt3__115system_categoryEv
	.p2align	1
	.type	_ZNSt3__115system_categoryEv,@function
	.cc_top _ZNSt3__115system_categoryEv.function,_ZNSt3__115system_categoryEv
	.p2align 2
_ZNSt3__115system_categoryEv:
	ENTSP_lu6 0
	ldaw r0, dp[_ZNSt3__112_GLOBAL__N_18categoryE]
	retsp 0
	.cc_bottom _ZNSt3__115system_categoryEv.function
.Lfunc_end28:
	.size	_ZNSt3__115system_categoryEv, .Lfunc_end28-_ZNSt3__115system_categoryEv

	.weak	_ZNSt3__114error_categoryD2Ev
	.p2align	1
	.type	_ZNSt3__114error_categoryD2Ev,@function
	.cc_top _ZNSt3__114error_categoryD2Ev.function,_ZNSt3__114error_categoryD2Ev
	.p2align 2
_ZNSt3__114error_categoryD2Ev:
	ENTSP_lu6 0
	retsp 0
	.cc_bottom _ZNSt3__114error_categoryD2Ev.function
.Lfunc_end29:
	.size	_ZNSt3__114error_categoryD2Ev, .Lfunc_end29-_ZNSt3__114error_categoryD2Ev

	.p2align	1
	.type	_ZNSt3__112_GLOBAL__N_114SystemCategoryD0Ev,@function
	.cc_top _ZNSt3__112_GLOBAL__N_114SystemCategoryD0Ev.function,_ZNSt3__112_GLOBAL__N_114SystemCategoryD0Ev
	.p2align 2
_ZNSt3__112_GLOBAL__N_114SystemCategoryD0Ev:
	ENTSP_lu6 2
	stw r4, sp[1]
	mov r4, r0
	bl _ZNSt3__114error_categoryD2Ev
	ldc r1, 4
	mov r0, r4
	bl _ZdlPvj
	ldw r4, sp[1]
	retsp 2
	.cc_bottom _ZNSt3__112_GLOBAL__N_114SystemCategoryD0Ev.function
.Lfunc_end30:
	.size	_ZNSt3__112_GLOBAL__N_114SystemCategoryD0Ev, .Lfunc_end30-_ZNSt3__112_GLOBAL__N_114SystemCategoryD0Ev

	.p2align	1
	.type	_ZNKSt3__112_GLOBAL__N_114SystemCategory4nameEv,@function
	.cc_top _ZNKSt3__112_GLOBAL__N_114SystemCategory4nameEv.function,_ZNKSt3__112_GLOBAL__N_114SystemCategory4nameEv
	.p2align 2
_ZNKSt3__112_GLOBAL__N_114SystemCategory4nameEv:
	ENTSP_lu6 0
	ldaw r11, cp[.L.str.4]
	mov r0, r11
	retsp 0
	.cc_bottom _ZNKSt3__112_GLOBAL__N_114SystemCategory4nameEv.function
.Lfunc_end31:
	.size	_ZNKSt3__112_GLOBAL__N_114SystemCategory4nameEv, .Lfunc_end31-_ZNKSt3__112_GLOBAL__N_114SystemCategory4nameEv

	.p2align	1
	.type	_ZNKSt3__112_GLOBAL__N_114SystemCategory7messageEi,@function
	.cc_top _ZNKSt3__112_GLOBAL__N_114SystemCategory7messageEi.function,_ZNKSt3__112_GLOBAL__N_114SystemCategory7messageEi
	.p2align 2
_ZNKSt3__112_GLOBAL__N_114SystemCategory7messageEi:
	ENTSP_lu6 0
	ldc r1, 0
	stw r1, r0[0]
	stw r1, r0[1]
	stw r1, r0[2]
	retsp 0
	.cc_bottom _ZNKSt3__112_GLOBAL__N_114SystemCategory7messageEi.function
.Lfunc_end32:
	.size	_ZNKSt3__112_GLOBAL__N_114SystemCategory7messageEi, .Lfunc_end32-_ZNKSt3__112_GLOBAL__N_114SystemCategory7messageEi

	.weak	_ZNSt3__120__throw_length_errorB8nn200100EPKc
	.p2align	1
	.type	_ZNSt3__120__throw_length_errorB8nn200100EPKc,@function
	.cc_top _ZNSt3__120__throw_length_errorB8nn200100EPKc.function,_ZNSt3__120__throw_length_errorB8nn200100EPKc
	.p2align 2
_ZNSt3__120__throw_length_errorB8nn200100EPKc:
	ENTSP_lu6 2
	mov r1, r0
	ldaw r11, cp[.L.str.6]
	mov r0, r11
	bl _ZNSt3__122__libcpp_verbose_abortEPKcz
	.cc_bottom _ZNSt3__120__throw_length_errorB8nn200100EPKc.function
.Lfunc_end33:
	.size	_ZNSt3__120__throw_length_errorB8nn200100EPKc, .Lfunc_end33-_ZNSt3__120__throw_length_errorB8nn200100EPKc

	.section	.dp.rodata,"awd",@progbits
	.cc_top _ZSt7nothrow.data,_ZSt7nothrow
	.globl	_ZSt7nothrow
	.weak	_ZSt7nothrow
	.p2align	2
	.type	_ZSt7nothrow,@object
	.size	_ZSt7nothrow, 1
_ZSt7nothrow:
	.space	1
	.space	3
	.cc_bottom _ZSt7nothrow.data
	.cc_top _ZTVSt9bad_alloc.data,_ZTVSt9bad_alloc
	.globl	_ZTVSt9bad_alloc
	.p2align	2
	.type	_ZTVSt9bad_alloc,@object
	.size	_ZTVSt9bad_alloc, 20
_ZTVSt9bad_alloc:
	.long	0
	.long	0
	.long	_ZNSt9bad_allocD1Ev
	.long	_ZNSt9bad_allocD0Ev
	.long	_ZNKSt9bad_alloc4whatEv
	.cc_bottom _ZTVSt9bad_alloc.data
	.section	.cp.rodata.string,"aMSc",@progbits
	.cc_top .L.str.data,.L.str
	.p2align	2
	.type	.L.str,@object
	.size	.L.str, 15
.L.str:
.asciiz"std::bad_alloc"
	.cc_bottom .L.str.data
	.cc_top .L.str.1.data,.L.str.1
	.p2align	2
	.type	.L.str.1,@object
	.size	.L.str.1, 15
.L.str.1:
.asciiz"std::exception"
	.cc_bottom .L.str.1.data
	.section	.dp.rodata,"awd",@progbits
	.cc_top _ZTVSt9exception.data,_ZTVSt9exception
	.globl	_ZTVSt9exception
	.p2align	2
	.type	_ZTVSt9exception,@object
	.size	_ZTVSt9exception, 20
_ZTVSt9exception:
	.long	0
	.long	0
	.long	_ZNSt9exceptionD1Ev
	.long	_ZNSt9exceptionD0Ev
	.long	_ZNKSt9exception4whatEv
	.cc_bottom _ZTVSt9exception.data
	.cc_top _ZTVNSt3__114error_categoryE.data,_ZTVNSt3__114error_categoryE
	.globl	_ZTVNSt3__114error_categoryE
	.p2align	2
	.type	_ZTVNSt3__114error_categoryE,@object
	.size	_ZTVNSt3__114error_categoryE, 36
_ZTVNSt3__114error_categoryE:
	.long	0
	.long	0
	.long	_ZNSt3__114error_categoryD1Ev
	.long	_ZNSt3__114error_categoryD0Ev
	.long	__cxa_pure_virtual
	.long	_ZNKSt3__114error_category23default_error_conditionEi
	.long	_ZNKSt3__114error_category10equivalentEiRKNS_15error_conditionE
	.long	_ZNKSt3__114error_category10equivalentERKNS_10error_codeEi
	.long	__cxa_pure_virtual
	.cc_bottom _ZTVNSt3__114error_categoryE.data
	.section	.cp.rodata,"ac",@progbits
	.cc_top _ZTVNSt3__112_GLOBAL__N_114SystemCategoryE.data,_ZTVNSt3__112_GLOBAL__N_114SystemCategoryE
	.p2align	2
	.type	_ZTVNSt3__112_GLOBAL__N_114SystemCategoryE,@object
	.size	_ZTVNSt3__112_GLOBAL__N_114SystemCategoryE, 36
_ZTVNSt3__112_GLOBAL__N_114SystemCategoryE:
	.long	0
	.long	0
	.long	_ZNSt3__114error_categoryD2Ev
	.long	_ZNSt3__112_GLOBAL__N_114SystemCategoryD0Ev
	.long	_ZNKSt3__112_GLOBAL__N_114SystemCategory4nameEv
	.long	_ZNKSt3__114error_category23default_error_conditionEi
	.long	_ZNKSt3__114error_category10equivalentEiRKNS_15error_conditionE
	.long	_ZNKSt3__114error_category10equivalentERKNS_10error_codeEi
	.long	_ZNKSt3__112_GLOBAL__N_114SystemCategory7messageEi
	.cc_bottom _ZTVNSt3__112_GLOBAL__N_114SystemCategoryE.data
	.section	.dp.data,"awd",@progbits
	.cc_top _ZNSt3__112_GLOBAL__N_18categoryE.data,_ZNSt3__112_GLOBAL__N_18categoryE
	.p2align	2
	.type	_ZNSt3__112_GLOBAL__N_18categoryE,@object
	.size	_ZNSt3__112_GLOBAL__N_18categoryE, 4
_ZNSt3__112_GLOBAL__N_18categoryE:
	.long	_ZTVNSt3__112_GLOBAL__N_114SystemCategoryE+8
	.cc_bottom _ZNSt3__112_GLOBAL__N_18categoryE.data
	.section	.cp.rodata.string,"aMSc",@progbits
	.cc_top .L.str.4.data,.L.str.4
	.p2align	2
	.type	.L.str.4,@object
	.size	.L.str.4, 7
.L.str.4:
.asciiz"system"
	.cc_bottom .L.str.4.data
	.cc_top .L.str.5.data,.L.str.5
	.p2align	2
	.type	.L.str.5,@object
	.size	.L.str.5, 13
.L.str.5:
.asciiz"basic_string"
	.cc_bottom .L.str.5.data
	.cc_top .L.str.6.data,.L.str.6
	.p2align	2
	.type	.L.str.6,@object
	.size	.L.str.6, 66
.L.str.6:
.asciiz"length_error was thrown in -fno-exceptions mode with message \"%s\""
	.cc_bottom .L.str.6.data
	.weak	_ZNSt3__112basic_stringIcNS_11char_traitsIcEENS_9allocatorIcEEEC1ERKS5_
	.type	_ZNSt3__112basic_stringIcNS_11char_traitsIcEENS_9allocatorIcEEEC1ERKS5_,@function
.set _ZNSt3__112basic_stringIcNS_11char_traitsIcEENS_9allocatorIcEEEC1ERKS5_, _ZNSt3__112basic_stringIcNS_11char_traitsIcEENS_9allocatorIcEEEC2ERKS5_
	.weak	_ZNSt3__112basic_stringIcNS_11char_traitsIcEENS_9allocatorIcEEED1Ev
	.type	_ZNSt3__112basic_stringIcNS_11char_traitsIcEENS_9allocatorIcEEED1Ev,@function
.set _ZNSt3__112basic_stringIcNS_11char_traitsIcEENS_9allocatorIcEEED1Ev, _ZNSt3__112basic_stringIcNS_11char_traitsIcEENS_9allocatorIcEEED2Ev
	.weak	_ZNSt9bad_allocC1Ev
	.type	_ZNSt9bad_allocC1Ev,@function
.set _ZNSt9bad_allocC1Ev, _ZNSt9bad_allocC2Ev
	.weak	_ZNSt9bad_allocD1Ev
	.type	_ZNSt9bad_allocD1Ev,@function
.set _ZNSt9bad_allocD1Ev, _ZNSt9bad_allocD2Ev
	.weak	_ZNSt9exceptionD1Ev
	.type	_ZNSt9exceptionD1Ev,@function
.set _ZNSt9exceptionD1Ev, _ZNSt9exceptionD2Ev
	.weak	_ZNSt3__114error_categoryD1Ev
	.type	_ZNSt3__114error_categoryD1Ev,@function
.set _ZNSt3__114error_categoryD1Ev, _ZNSt3__114error_categoryD2Ev
	.globl	_Znwj.nstackwords
	.weak	_Znwj.nstackwords
	.set	_Znwj.nstackwords,((abort.nstackwords $M malloc.nstackwords) + 2)
	.globl	_Znwj.maxcores
	.weak	_Znwj.maxcores
	.set	_Znwj.maxcores,abort.maxcores $M malloc.maxcores $M 1
	.globl	_Znwj.maxtimers
	.weak	_Znwj.maxtimers
	.set	_Znwj.maxtimers,abort.maxtimers $M malloc.maxtimers $M 0
	.globl	_Znwj.maxchanends
	.weak	_Znwj.maxchanends
	.set	_Znwj.maxchanends,abort.maxchanends $M malloc.maxchanends $M 0
	.globl	_ZnwjRKSt9nothrow_t.nstackwords
	.weak	_ZnwjRKSt9nothrow_t.nstackwords
	.set	_ZnwjRKSt9nothrow_t.nstackwords,((malloc.nstackwords) + 2)
	.globl	_ZnwjRKSt9nothrow_t.maxcores
	.weak	_ZnwjRKSt9nothrow_t.maxcores
	.set	_ZnwjRKSt9nothrow_t.maxcores,malloc.maxcores $M 1
	.globl	_ZnwjRKSt9nothrow_t.maxtimers
	.weak	_ZnwjRKSt9nothrow_t.maxtimers
	.set	_ZnwjRKSt9nothrow_t.maxtimers,malloc.maxtimers $M 0
	.globl	_ZnwjRKSt9nothrow_t.maxchanends
	.weak	_ZnwjRKSt9nothrow_t.maxchanends
	.set	_ZnwjRKSt9nothrow_t.maxchanends,malloc.maxchanends $M 0
	.globl	_ZdlPv.nstackwords
	.weak	_ZdlPv.nstackwords
	.set	_ZdlPv.nstackwords,((free.nstackwords) + 2)
	.globl	_ZdlPv.maxcores
	.weak	_ZdlPv.maxcores
	.set	_ZdlPv.maxcores,free.maxcores $M 1
	.globl	_ZdlPv.maxtimers
	.weak	_ZdlPv.maxtimers
	.set	_ZdlPv.maxtimers,free.maxtimers $M 0
	.globl	_ZdlPv.maxchanends
	.weak	_ZdlPv.maxchanends
	.set	_ZdlPv.maxchanends,free.maxchanends $M 0
	.globl	_ZdlPvj.nstackwords
	.weak	_ZdlPvj.nstackwords
	.set	_ZdlPvj.nstackwords,((free.nstackwords) + 2)
	.globl	_ZdlPvj.maxcores
	.weak	_ZdlPvj.maxcores
	.set	_ZdlPvj.maxcores,free.maxcores $M 1
	.globl	_ZdlPvj.maxtimers
	.weak	_ZdlPvj.maxtimers
	.set	_ZdlPvj.maxtimers,free.maxtimers $M 0
	.globl	_ZdlPvj.maxchanends
	.weak	_ZdlPvj.maxchanends
	.set	_ZdlPvj.maxchanends,free.maxchanends $M 0
	.globl	_ZNSt3__112basic_stringIcNS_11char_traitsIcEENS_9allocatorIcEEEC2ERKS5_.nstackwords
	.weak	_ZNSt3__112basic_stringIcNS_11char_traitsIcEENS_9allocatorIcEEEC2ERKS5_.nstackwords
	.set	_ZNSt3__112basic_stringIcNS_11char_traitsIcEENS_9allocatorIcEEEC2ERKS5_.nstackwords,((_ZNSt3__112basic_stringIcNS_11char_traitsIcEENS_9allocatorIcEEE25__init_copy_ctor_externalEPKcj.nstackwords $M __memcpy_4.nstackwords) + 2)
	.globl	_ZNSt3__112basic_stringIcNS_11char_traitsIcEENS_9allocatorIcEEEC2ERKS5_.maxcores
	.weak	_ZNSt3__112basic_stringIcNS_11char_traitsIcEENS_9allocatorIcEEEC2ERKS5_.maxcores
	.set	_ZNSt3__112basic_stringIcNS_11char_traitsIcEENS_9allocatorIcEEEC2ERKS5_.maxcores,_ZNSt3__112basic_stringIcNS_11char_traitsIcEENS_9allocatorIcEEE25__init_copy_ctor_externalEPKcj.maxcores $M __memcpy_4.maxcores $M 1
	.globl	_ZNSt3__112basic_stringIcNS_11char_traitsIcEENS_9allocatorIcEEEC2ERKS5_.maxtimers
	.weak	_ZNSt3__112basic_stringIcNS_11char_traitsIcEENS_9allocatorIcEEEC2ERKS5_.maxtimers
	.set	_ZNSt3__112basic_stringIcNS_11char_traitsIcEENS_9allocatorIcEEEC2ERKS5_.maxtimers,_ZNSt3__112basic_stringIcNS_11char_traitsIcEENS_9allocatorIcEEE25__init_copy_ctor_externalEPKcj.maxtimers $M __memcpy_4.maxtimers $M 0
	.globl	_ZNSt3__112basic_stringIcNS_11char_traitsIcEENS_9allocatorIcEEEC2ERKS5_.maxchanends
	.weak	_ZNSt3__112basic_stringIcNS_11char_traitsIcEENS_9allocatorIcEEEC2ERKS5_.maxchanends
	.set	_ZNSt3__112basic_stringIcNS_11char_traitsIcEENS_9allocatorIcEEEC2ERKS5_.maxchanends,_ZNSt3__112basic_stringIcNS_11char_traitsIcEENS_9allocatorIcEEE25__init_copy_ctor_externalEPKcj.maxchanends $M __memcpy_4.maxchanends $M 0
	.globl	_ZNSt3__112basic_stringIcNS_11char_traitsIcEENS_9allocatorIcEEE25__init_copy_ctor_externalEPKcj.nstackwords
	.weak	_ZNSt3__112basic_stringIcNS_11char_traitsIcEENS_9allocatorIcEEE25__init_copy_ctor_externalEPKcj.nstackwords
	.set	_ZNSt3__112basic_stringIcNS_11char_traitsIcEENS_9allocatorIcEEE25__init_copy_ctor_externalEPKcj.nstackwords,((_ZNSt3__112basic_stringIcNS_11char_traitsIcEENS_9allocatorIcEEE20__throw_length_errorB8nn200100Ev.nstackwords $M _Znwj.nstackwords $M memmove.nstackwords) + 6)
	.globl	_ZNSt3__112basic_stringIcNS_11char_traitsIcEENS_9allocatorIcEEE25__init_copy_ctor_externalEPKcj.maxcores
	.weak	_ZNSt3__112basic_stringIcNS_11char_traitsIcEENS_9allocatorIcEEE25__init_copy_ctor_externalEPKcj.maxcores
	.set	_ZNSt3__112basic_stringIcNS_11char_traitsIcEENS_9allocatorIcEEE25__init_copy_ctor_externalEPKcj.maxcores,_ZNSt3__112basic_stringIcNS_11char_traitsIcEENS_9allocatorIcEEE20__throw_length_errorB8nn200100Ev.maxcores $M _Znwj.maxcores $M memmove.maxcores $M 1
	.globl	_ZNSt3__112basic_stringIcNS_11char_traitsIcEENS_9allocatorIcEEE25__init_copy_ctor_externalEPKcj.maxtimers
	.weak	_ZNSt3__112basic_stringIcNS_11char_traitsIcEENS_9allocatorIcEEE25__init_copy_ctor_externalEPKcj.maxtimers
	.set	_ZNSt3__112basic_stringIcNS_11char_traitsIcEENS_9allocatorIcEEE25__init_copy_ctor_externalEPKcj.maxtimers,_ZNSt3__112basic_stringIcNS_11char_traitsIcEENS_9allocatorIcEEE20__throw_length_errorB8nn200100Ev.maxtimers $M _Znwj.maxtimers $M memmove.maxtimers $M 0
	.globl	_ZNSt3__112basic_stringIcNS_11char_traitsIcEENS_9allocatorIcEEE25__init_copy_ctor_externalEPKcj.maxchanends
	.weak	_ZNSt3__112basic_stringIcNS_11char_traitsIcEENS_9allocatorIcEEE25__init_copy_ctor_externalEPKcj.maxchanends
	.set	_ZNSt3__112basic_stringIcNS_11char_traitsIcEENS_9allocatorIcEEE25__init_copy_ctor_externalEPKcj.maxchanends,_ZNSt3__112basic_stringIcNS_11char_traitsIcEENS_9allocatorIcEEE20__throw_length_errorB8nn200100Ev.maxchanends $M _Znwj.maxchanends $M memmove.maxchanends $M 0
	.globl	_ZNSt3__112basic_stringIcNS_11char_traitsIcEENS_9allocatorIcEEED2Ev.nstackwords
	.weak	_ZNSt3__112basic_stringIcNS_11char_traitsIcEENS_9allocatorIcEEED2Ev.nstackwords
	.set	_ZNSt3__112basic_stringIcNS_11char_traitsIcEENS_9allocatorIcEEED2Ev.nstackwords,((_ZdlPvj.nstackwords) + 2)
	.globl	_ZNSt3__112basic_stringIcNS_11char_traitsIcEENS_9allocatorIcEEED2Ev.maxcores
	.weak	_ZNSt3__112basic_stringIcNS_11char_traitsIcEENS_9allocatorIcEEED2Ev.maxcores
	.set	_ZNSt3__112basic_stringIcNS_11char_traitsIcEENS_9allocatorIcEEED2Ev.maxcores,_ZdlPvj.maxcores $M 1
	.globl	_ZNSt3__112basic_stringIcNS_11char_traitsIcEENS_9allocatorIcEEED2Ev.maxtimers
	.weak	_ZNSt3__112basic_stringIcNS_11char_traitsIcEENS_9allocatorIcEEED2Ev.maxtimers
	.set	_ZNSt3__112basic_stringIcNS_11char_traitsIcEENS_9allocatorIcEEED2Ev.maxtimers,_ZdlPvj.maxtimers $M 0
	.globl	_ZNSt3__112basic_stringIcNS_11char_traitsIcEENS_9allocatorIcEEED2Ev.maxchanends
	.weak	_ZNSt3__112basic_stringIcNS_11char_traitsIcEENS_9allocatorIcEEED2Ev.maxchanends
	.set	_ZNSt3__112basic_stringIcNS_11char_traitsIcEENS_9allocatorIcEEED2Ev.maxchanends,_ZdlPvj.maxchanends $M 0
	.globl	_ZNSt3__112basic_stringIcNS_11char_traitsIcEENS_9allocatorIcEEEaSERKS5_.nstackwords
	.weak	_ZNSt3__112basic_stringIcNS_11char_traitsIcEENS_9allocatorIcEEEaSERKS5_.nstackwords
	.set	_ZNSt3__112basic_stringIcNS_11char_traitsIcEENS_9allocatorIcEEEaSERKS5_.nstackwords,((_ZNSt3__112basic_stringIcNS_11char_traitsIcEENS_9allocatorIcEEE17__assign_no_aliasILb0EEERS5_PKcj.nstackwords $M _ZNSt3__112basic_stringIcNS_11char_traitsIcEENS_9allocatorIcEEE17__assign_no_aliasILb1EEERS5_PKcj.nstackwords $M __memcpy_4.nstackwords) + 2)
	.globl	_ZNSt3__112basic_stringIcNS_11char_traitsIcEENS_9allocatorIcEEEaSERKS5_.maxcores
	.weak	_ZNSt3__112basic_stringIcNS_11char_traitsIcEENS_9allocatorIcEEEaSERKS5_.maxcores
	.set	_ZNSt3__112basic_stringIcNS_11char_traitsIcEENS_9allocatorIcEEEaSERKS5_.maxcores,_ZNSt3__112basic_stringIcNS_11char_traitsIcEENS_9allocatorIcEEE17__assign_no_aliasILb0EEERS5_PKcj.maxcores $M _ZNSt3__112basic_stringIcNS_11char_traitsIcEENS_9allocatorIcEEE17__assign_no_aliasILb1EEERS5_PKcj.maxcores $M __memcpy_4.maxcores $M 1
	.globl	_ZNSt3__112basic_stringIcNS_11char_traitsIcEENS_9allocatorIcEEEaSERKS5_.maxtimers
	.weak	_ZNSt3__112basic_stringIcNS_11char_traitsIcEENS_9allocatorIcEEEaSERKS5_.maxtimers
	.set	_ZNSt3__112basic_stringIcNS_11char_traitsIcEENS_9allocatorIcEEEaSERKS5_.maxtimers,_ZNSt3__112basic_stringIcNS_11char_traitsIcEENS_9allocatorIcEEE17__assign_no_aliasILb0EEERS5_PKcj.maxtimers $M _ZNSt3__112basic_stringIcNS_11char_traitsIcEENS_9allocatorIcEEE17__assign_no_aliasILb1EEERS5_PKcj.maxtimers $M __memcpy_4.maxtimers $M 0
	.globl	_ZNSt3__112basic_stringIcNS_11char_traitsIcEENS_9allocatorIcEEEaSERKS5_.maxchanends
	.weak	_ZNSt3__112basic_stringIcNS_11char_traitsIcEENS_9allocatorIcEEEaSERKS5_.maxchanends
	.set	_ZNSt3__112basic_stringIcNS_11char_traitsIcEENS_9allocatorIcEEEaSERKS5_.maxchanends,_ZNSt3__112basic_stringIcNS_11char_traitsIcEENS_9allocatorIcEEE17__assign_no_aliasILb0EEERS5_PKcj.maxchanends $M _ZNSt3__112basic_stringIcNS_11char_traitsIcEENS_9allocatorIcEEE17__assign_no_aliasILb1EEERS5_PKcj.maxchanends $M __memcpy_4.maxchanends $M 0
	.globl	_ZNSt3__112basic_stringIcNS_11char_traitsIcEENS_9allocatorIcEEE17__assign_no_aliasILb1EEERS5_PKcj.nstackwords
	.weak	_ZNSt3__112basic_stringIcNS_11char_traitsIcEENS_9allocatorIcEEE17__assign_no_aliasILb1EEERS5_PKcj.nstackwords
	.set	_ZNSt3__112basic_stringIcNS_11char_traitsIcEENS_9allocatorIcEEE17__assign_no_aliasILb1EEERS5_PKcj.nstackwords,((_ZNSt3__112basic_stringIcNS_11char_traitsIcEENS_9allocatorIcEEE21__grow_by_and_replaceEjjjjjjPKc.nstackwords $M memmove.nstackwords) + 10)
	.globl	_ZNSt3__112basic_stringIcNS_11char_traitsIcEENS_9allocatorIcEEE17__assign_no_aliasILb1EEERS5_PKcj.maxcores
	.weak	_ZNSt3__112basic_stringIcNS_11char_traitsIcEENS_9allocatorIcEEE17__assign_no_aliasILb1EEERS5_PKcj.maxcores
	.set	_ZNSt3__112basic_stringIcNS_11char_traitsIcEENS_9allocatorIcEEE17__assign_no_aliasILb1EEERS5_PKcj.maxcores,_ZNSt3__112basic_stringIcNS_11char_traitsIcEENS_9allocatorIcEEE21__grow_by_and_replaceEjjjjjjPKc.maxcores $M memmove.maxcores $M 1
	.globl	_ZNSt3__112basic_stringIcNS_11char_traitsIcEENS_9allocatorIcEEE17__assign_no_aliasILb1EEERS5_PKcj.maxtimers
	.weak	_ZNSt3__112basic_stringIcNS_11char_traitsIcEENS_9allocatorIcEEE17__assign_no_aliasILb1EEERS5_PKcj.maxtimers
	.set	_ZNSt3__112basic_stringIcNS_11char_traitsIcEENS_9allocatorIcEEE17__assign_no_aliasILb1EEERS5_PKcj.maxtimers,_ZNSt3__112basic_stringIcNS_11char_traitsIcEENS_9allocatorIcEEE21__grow_by_and_replaceEjjjjjjPKc.maxtimers $M memmove.maxtimers $M 0
	.globl	_ZNSt3__112basic_stringIcNS_11char_traitsIcEENS_9allocatorIcEEE17__assign_no_aliasILb1EEERS5_PKcj.maxchanends
	.weak	_ZNSt3__112basic_stringIcNS_11char_traitsIcEENS_9allocatorIcEEE17__assign_no_aliasILb1EEERS5_PKcj.maxchanends
	.set	_ZNSt3__112basic_stringIcNS_11char_traitsIcEENS_9allocatorIcEEE17__assign_no_aliasILb1EEERS5_PKcj.maxchanends,_ZNSt3__112basic_stringIcNS_11char_traitsIcEENS_9allocatorIcEEE21__grow_by_and_replaceEjjjjjjPKc.maxchanends $M memmove.maxchanends $M 0
	.globl	_ZNSt3__112basic_stringIcNS_11char_traitsIcEENS_9allocatorIcEEE17__assign_no_aliasILb0EEERS5_PKcj.nstackwords
	.weak	_ZNSt3__112basic_stringIcNS_11char_traitsIcEENS_9allocatorIcEEE17__assign_no_aliasILb0EEERS5_PKcj.nstackwords
	.set	_ZNSt3__112basic_stringIcNS_11char_traitsIcEENS_9allocatorIcEEE17__assign_no_aliasILb0EEERS5_PKcj.nstackwords,((_ZNSt3__112basic_stringIcNS_11char_traitsIcEENS_9allocatorIcEEE21__grow_by_and_replaceEjjjjjjPKc.nstackwords $M memmove.nstackwords) + 8)
	.globl	_ZNSt3__112basic_stringIcNS_11char_traitsIcEENS_9allocatorIcEEE17__assign_no_aliasILb0EEERS5_PKcj.maxcores
	.weak	_ZNSt3__112basic_stringIcNS_11char_traitsIcEENS_9allocatorIcEEE17__assign_no_aliasILb0EEERS5_PKcj.maxcores
	.set	_ZNSt3__112basic_stringIcNS_11char_traitsIcEENS_9allocatorIcEEE17__assign_no_aliasILb0EEERS5_PKcj.maxcores,_ZNSt3__112basic_stringIcNS_11char_traitsIcEENS_9allocatorIcEEE21__grow_by_and_replaceEjjjjjjPKc.maxcores $M memmove.maxcores $M 1
	.globl	_ZNSt3__112basic_stringIcNS_11char_traitsIcEENS_9allocatorIcEEE17__assign_no_aliasILb0EEERS5_PKcj.maxtimers
	.weak	_ZNSt3__112basic_stringIcNS_11char_traitsIcEENS_9allocatorIcEEE17__assign_no_aliasILb0EEERS5_PKcj.maxtimers
	.set	_ZNSt3__112basic_stringIcNS_11char_traitsIcEENS_9allocatorIcEEE17__assign_no_aliasILb0EEERS5_PKcj.maxtimers,_ZNSt3__112basic_stringIcNS_11char_traitsIcEENS_9allocatorIcEEE21__grow_by_and_replaceEjjjjjjPKc.maxtimers $M memmove.maxtimers $M 0
	.globl	_ZNSt3__112basic_stringIcNS_11char_traitsIcEENS_9allocatorIcEEE17__assign_no_aliasILb0EEERS5_PKcj.maxchanends
	.weak	_ZNSt3__112basic_stringIcNS_11char_traitsIcEENS_9allocatorIcEEE17__assign_no_aliasILb0EEERS5_PKcj.maxchanends
	.set	_ZNSt3__112basic_stringIcNS_11char_traitsIcEENS_9allocatorIcEEE17__assign_no_aliasILb0EEERS5_PKcj.maxchanends,_ZNSt3__112basic_stringIcNS_11char_traitsIcEENS_9allocatorIcEEE21__grow_by_and_replaceEjjjjjjPKc.maxchanends $M memmove.maxchanends $M 0
	.globl	_ZNSt3__112basic_stringIcNS_11char_traitsIcEENS_9allocatorIcEEE6assignEPKcj.nstackwords
	.weak	_ZNSt3__112basic_stringIcNS_11char_traitsIcEENS_9allocatorIcEEE6assignEPKcj.nstackwords
	.set	_ZNSt3__112basic_stringIcNS_11char_traitsIcEENS_9allocatorIcEEE6assignEPKcj.nstackwords,((_ZNSt3__112basic_stringIcNS_11char_traitsIcEENS_9allocatorIcEEE17__assign_externalEPKcj.nstackwords) + 2)
	.globl	_ZNSt3__112basic_stringIcNS_11char_traitsIcEENS_9allocatorIcEEE6assignEPKcj.maxcores
	.weak	_ZNSt3__112basic_stringIcNS_11char_traitsIcEENS_9allocatorIcEEE6assignEPKcj.maxcores
	.set	_ZNSt3__112basic_stringIcNS_11char_traitsIcEENS_9allocatorIcEEE6assignEPKcj.maxcores,_ZNSt3__112basic_stringIcNS_11char_traitsIcEENS_9allocatorIcEEE17__assign_externalEPKcj.maxcores $M 1
	.globl	_ZNSt3__112basic_stringIcNS_11char_traitsIcEENS_9allocatorIcEEE6assignEPKcj.maxtimers
	.weak	_ZNSt3__112basic_stringIcNS_11char_traitsIcEENS_9allocatorIcEEE6assignEPKcj.maxtimers
	.set	_ZNSt3__112basic_stringIcNS_11char_traitsIcEENS_9allocatorIcEEE6assignEPKcj.maxtimers,_ZNSt3__112basic_stringIcNS_11char_traitsIcEENS_9allocatorIcEEE17__assign_externalEPKcj.maxtimers $M 0
	.globl	_ZNSt3__112basic_stringIcNS_11char_traitsIcEENS_9allocatorIcEEE6assignEPKcj.maxchanends
	.weak	_ZNSt3__112basic_stringIcNS_11char_traitsIcEENS_9allocatorIcEEE6assignEPKcj.maxchanends
	.set	_ZNSt3__112basic_stringIcNS_11char_traitsIcEENS_9allocatorIcEEE6assignEPKcj.maxchanends,_ZNSt3__112basic_stringIcNS_11char_traitsIcEENS_9allocatorIcEEE17__assign_externalEPKcj.maxchanends $M 0
	.globl	_ZNSt3__112basic_stringIcNS_11char_traitsIcEENS_9allocatorIcEEE17__assign_externalEPKcj.nstackwords
	.weak	_ZNSt3__112basic_stringIcNS_11char_traitsIcEENS_9allocatorIcEEE17__assign_externalEPKcj.nstackwords
	.set	_ZNSt3__112basic_stringIcNS_11char_traitsIcEENS_9allocatorIcEEE17__assign_externalEPKcj.nstackwords,((_ZNSt3__112basic_stringIcNS_11char_traitsIcEENS_9allocatorIcEEE21__grow_by_and_replaceEjjjjjjPKc.nstackwords $M memmove.nstackwords) + 10)
	.globl	_ZNSt3__112basic_stringIcNS_11char_traitsIcEENS_9allocatorIcEEE17__assign_externalEPKcj.maxcores
	.weak	_ZNSt3__112basic_stringIcNS_11char_traitsIcEENS_9allocatorIcEEE17__assign_externalEPKcj.maxcores
	.set	_ZNSt3__112basic_stringIcNS_11char_traitsIcEENS_9allocatorIcEEE17__assign_externalEPKcj.maxcores,_ZNSt3__112basic_stringIcNS_11char_traitsIcEENS_9allocatorIcEEE21__grow_by_and_replaceEjjjjjjPKc.maxcores $M memmove.maxcores $M 1
	.globl	_ZNSt3__112basic_stringIcNS_11char_traitsIcEENS_9allocatorIcEEE17__assign_externalEPKcj.maxtimers
	.weak	_ZNSt3__112basic_stringIcNS_11char_traitsIcEENS_9allocatorIcEEE17__assign_externalEPKcj.maxtimers
	.set	_ZNSt3__112basic_stringIcNS_11char_traitsIcEENS_9allocatorIcEEE17__assign_externalEPKcj.maxtimers,_ZNSt3__112basic_stringIcNS_11char_traitsIcEENS_9allocatorIcEEE21__grow_by_and_replaceEjjjjjjPKc.maxtimers $M memmove.maxtimers $M 0
	.globl	_ZNSt3__112basic_stringIcNS_11char_traitsIcEENS_9allocatorIcEEE17__assign_externalEPKcj.maxchanends
	.weak	_ZNSt3__112basic_stringIcNS_11char_traitsIcEENS_9allocatorIcEEE17__assign_externalEPKcj.maxchanends
	.set	_ZNSt3__112basic_stringIcNS_11char_traitsIcEENS_9allocatorIcEEE17__assign_externalEPKcj.maxchanends,_ZNSt3__112basic_stringIcNS_11char_traitsIcEENS_9allocatorIcEEE21__grow_by_and_replaceEjjjjjjPKc.maxchanends $M memmove.maxchanends $M 0
	.globl	_ZNSt3__112basic_stringIcNS_11char_traitsIcEENS_9allocatorIcEEE6__initEPKcj.nstackwords
	.weak	_ZNSt3__112basic_stringIcNS_11char_traitsIcEENS_9allocatorIcEEE6__initEPKcj.nstackwords
	.set	_ZNSt3__112basic_stringIcNS_11char_traitsIcEENS_9allocatorIcEEE6__initEPKcj.nstackwords,((_ZNSt3__112basic_stringIcNS_11char_traitsIcEENS_9allocatorIcEEE20__throw_length_errorB8nn200100Ev.nstackwords $M _Znwj.nstackwords $M memmove.nstackwords) + 8)
	.globl	_ZNSt3__112basic_stringIcNS_11char_traitsIcEENS_9allocatorIcEEE6__initEPKcj.maxcores
	.weak	_ZNSt3__112basic_stringIcNS_11char_traitsIcEENS_9allocatorIcEEE6__initEPKcj.maxcores
	.set	_ZNSt3__112basic_stringIcNS_11char_traitsIcEENS_9allocatorIcEEE6__initEPKcj.maxcores,_ZNSt3__112basic_stringIcNS_11char_traitsIcEENS_9allocatorIcEEE20__throw_length_errorB8nn200100Ev.maxcores $M _Znwj.maxcores $M memmove.maxcores $M 1
	.globl	_ZNSt3__112basic_stringIcNS_11char_traitsIcEENS_9allocatorIcEEE6__initEPKcj.maxtimers
	.weak	_ZNSt3__112basic_stringIcNS_11char_traitsIcEENS_9allocatorIcEEE6__initEPKcj.maxtimers
	.set	_ZNSt3__112basic_stringIcNS_11char_traitsIcEENS_9allocatorIcEEE6__initEPKcj.maxtimers,_ZNSt3__112basic_stringIcNS_11char_traitsIcEENS_9allocatorIcEEE20__throw_length_errorB8nn200100Ev.maxtimers $M _Znwj.maxtimers $M memmove.maxtimers $M 0
	.globl	_ZNSt3__112basic_stringIcNS_11char_traitsIcEENS_9allocatorIcEEE6__initEPKcj.maxchanends
	.weak	_ZNSt3__112basic_stringIcNS_11char_traitsIcEENS_9allocatorIcEEE6__initEPKcj.maxchanends
	.set	_ZNSt3__112basic_stringIcNS_11char_traitsIcEENS_9allocatorIcEEE6__initEPKcj.maxchanends,_ZNSt3__112basic_stringIcNS_11char_traitsIcEENS_9allocatorIcEEE20__throw_length_errorB8nn200100Ev.maxchanends $M _Znwj.maxchanends $M memmove.maxchanends $M 0
	.globl	_ZNSt3__112basic_stringIcNS_11char_traitsIcEENS_9allocatorIcEEE20__throw_length_errorB8nn200100Ev.nstackwords
	.weak	_ZNSt3__112basic_stringIcNS_11char_traitsIcEENS_9allocatorIcEEE20__throw_length_errorB8nn200100Ev.nstackwords
	.set	_ZNSt3__112basic_stringIcNS_11char_traitsIcEENS_9allocatorIcEEE20__throw_length_errorB8nn200100Ev.nstackwords,((_ZNSt3__120__throw_length_errorB8nn200100EPKc.nstackwords) + 2)
	.globl	_ZNSt3__112basic_stringIcNS_11char_traitsIcEENS_9allocatorIcEEE20__throw_length_errorB8nn200100Ev.maxcores
	.weak	_ZNSt3__112basic_stringIcNS_11char_traitsIcEENS_9allocatorIcEEE20__throw_length_errorB8nn200100Ev.maxcores
	.set	_ZNSt3__112basic_stringIcNS_11char_traitsIcEENS_9allocatorIcEEE20__throw_length_errorB8nn200100Ev.maxcores,_ZNSt3__120__throw_length_errorB8nn200100EPKc.maxcores $M 1
	.globl	_ZNSt3__112basic_stringIcNS_11char_traitsIcEENS_9allocatorIcEEE20__throw_length_errorB8nn200100Ev.maxtimers
	.weak	_ZNSt3__112basic_stringIcNS_11char_traitsIcEENS_9allocatorIcEEE20__throw_length_errorB8nn200100Ev.maxtimers
	.set	_ZNSt3__112basic_stringIcNS_11char_traitsIcEENS_9allocatorIcEEE20__throw_length_errorB8nn200100Ev.maxtimers,_ZNSt3__120__throw_length_errorB8nn200100EPKc.maxtimers $M 0
	.globl	_ZNSt3__112basic_stringIcNS_11char_traitsIcEENS_9allocatorIcEEE20__throw_length_errorB8nn200100Ev.maxchanends
	.weak	_ZNSt3__112basic_stringIcNS_11char_traitsIcEENS_9allocatorIcEEE20__throw_length_errorB8nn200100Ev.maxchanends
	.set	_ZNSt3__112basic_stringIcNS_11char_traitsIcEENS_9allocatorIcEEE20__throw_length_errorB8nn200100Ev.maxchanends,_ZNSt3__120__throw_length_errorB8nn200100EPKc.maxchanends $M 0
	.globl	_ZNSt3__112basic_stringIcNS_11char_traitsIcEENS_9allocatorIcEEE21__grow_by_and_replaceEjjjjjjPKc.nstackwords
	.weak	_ZNSt3__112basic_stringIcNS_11char_traitsIcEENS_9allocatorIcEEE21__grow_by_and_replaceEjjjjjjPKc.nstackwords
	.set	_ZNSt3__112basic_stringIcNS_11char_traitsIcEENS_9allocatorIcEEE21__grow_by_and_replaceEjjjjjjPKc.nstackwords,((_ZNSt3__112basic_stringIcNS_11char_traitsIcEENS_9allocatorIcEEE20__throw_length_errorB8nn200100Ev.nstackwords $M _ZdlPvj.nstackwords $M _Znwj.nstackwords $M memcpy.nstackwords $M memmove.nstackwords) + 12)
	.globl	_ZNSt3__112basic_stringIcNS_11char_traitsIcEENS_9allocatorIcEEE21__grow_by_and_replaceEjjjjjjPKc.maxcores
	.weak	_ZNSt3__112basic_stringIcNS_11char_traitsIcEENS_9allocatorIcEEE21__grow_by_and_replaceEjjjjjjPKc.maxcores
	.set	_ZNSt3__112basic_stringIcNS_11char_traitsIcEENS_9allocatorIcEEE21__grow_by_and_replaceEjjjjjjPKc.maxcores,_ZNSt3__112basic_stringIcNS_11char_traitsIcEENS_9allocatorIcEEE20__throw_length_errorB8nn200100Ev.maxcores $M _ZdlPvj.maxcores $M _Znwj.maxcores $M memcpy.maxcores $M memmove.maxcores $M 1
	.globl	_ZNSt3__112basic_stringIcNS_11char_traitsIcEENS_9allocatorIcEEE21__grow_by_and_replaceEjjjjjjPKc.maxtimers
	.weak	_ZNSt3__112basic_stringIcNS_11char_traitsIcEENS_9allocatorIcEEE21__grow_by_and_replaceEjjjjjjPKc.maxtimers
	.set	_ZNSt3__112basic_stringIcNS_11char_traitsIcEENS_9allocatorIcEEE21__grow_by_and_replaceEjjjjjjPKc.maxtimers,_ZNSt3__112basic_stringIcNS_11char_traitsIcEENS_9allocatorIcEEE20__throw_length_errorB8nn200100Ev.maxtimers $M _ZdlPvj.maxtimers $M _Znwj.maxtimers $M memcpy.maxtimers $M memmove.maxtimers $M 0
	.globl	_ZNSt3__112basic_stringIcNS_11char_traitsIcEENS_9allocatorIcEEE21__grow_by_and_replaceEjjjjjjPKc.maxchanends
	.weak	_ZNSt3__112basic_stringIcNS_11char_traitsIcEENS_9allocatorIcEEE21__grow_by_and_replaceEjjjjjjPKc.maxchanends
	.set	_ZNSt3__112basic_stringIcNS_11char_traitsIcEENS_9allocatorIcEEE21__grow_by_and_replaceEjjjjjjPKc.maxchanends,_ZNSt3__112basic_stringIcNS_11char_traitsIcEENS_9allocatorIcEEE20__throw_length_errorB8nn200100Ev.maxchanends $M _ZdlPvj.maxchanends $M _Znwj.maxchanends $M memcpy.maxchanends $M memmove.maxchanends $M 0
	.globl	_ZSt9terminatev.nstackwords
	.weak	_ZSt9terminatev.nstackwords
	.set	_ZSt9terminatev.nstackwords,((abort.nstackwords) + 2)
	.globl	_ZSt9terminatev.maxcores
	.weak	_ZSt9terminatev.maxcores
	.set	_ZSt9terminatev.maxcores,abort.maxcores $M 1
	.globl	_ZSt9terminatev.maxtimers
	.weak	_ZSt9terminatev.maxtimers
	.set	_ZSt9terminatev.maxtimers,abort.maxtimers $M 0
	.globl	_ZSt9terminatev.maxchanends
	.weak	_ZSt9terminatev.maxchanends
	.set	_ZSt9terminatev.maxchanends,abort.maxchanends $M 0
	.globl	_ZNSt9bad_allocC2Ev.nstackwords
	.weak	_ZNSt9bad_allocC2Ev.nstackwords
	.set	_ZNSt9bad_allocC2Ev.nstackwords,0
	.globl	_ZNSt9bad_allocC2Ev.maxcores
	.weak	_ZNSt9bad_allocC2Ev.maxcores
	.set	_ZNSt9bad_allocC2Ev.maxcores,1
	.globl	_ZNSt9bad_allocC2Ev.maxtimers
	.weak	_ZNSt9bad_allocC2Ev.maxtimers
	.set	_ZNSt9bad_allocC2Ev.maxtimers,0
	.globl	_ZNSt9bad_allocC2Ev.maxchanends
	.weak	_ZNSt9bad_allocC2Ev.maxchanends
	.set	_ZNSt9bad_allocC2Ev.maxchanends,0
	.globl	_ZNSt9bad_allocD2Ev.nstackwords
	.weak	_ZNSt9bad_allocD2Ev.nstackwords
	.set	_ZNSt9bad_allocD2Ev.nstackwords,((_ZNSt9exceptionD2Ev.nstackwords) + 2)
	.globl	_ZNSt9bad_allocD2Ev.maxcores
	.weak	_ZNSt9bad_allocD2Ev.maxcores
	.set	_ZNSt9bad_allocD2Ev.maxcores,_ZNSt9exceptionD2Ev.maxcores $M 1
	.globl	_ZNSt9bad_allocD2Ev.maxtimers
	.weak	_ZNSt9bad_allocD2Ev.maxtimers
	.set	_ZNSt9bad_allocD2Ev.maxtimers,_ZNSt9exceptionD2Ev.maxtimers $M 0
	.globl	_ZNSt9bad_allocD2Ev.maxchanends
	.weak	_ZNSt9bad_allocD2Ev.maxchanends
	.set	_ZNSt9bad_allocD2Ev.maxchanends,_ZNSt9exceptionD2Ev.maxchanends $M 0
	.globl	_ZNSt9exceptionD2Ev.nstackwords
	.weak	_ZNSt9exceptionD2Ev.nstackwords
	.set	_ZNSt9exceptionD2Ev.nstackwords,0
	.globl	_ZNSt9exceptionD2Ev.maxcores
	.weak	_ZNSt9exceptionD2Ev.maxcores
	.set	_ZNSt9exceptionD2Ev.maxcores,1
	.globl	_ZNSt9exceptionD2Ev.maxtimers
	.weak	_ZNSt9exceptionD2Ev.maxtimers
	.set	_ZNSt9exceptionD2Ev.maxtimers,0
	.globl	_ZNSt9exceptionD2Ev.maxchanends
	.weak	_ZNSt9exceptionD2Ev.maxchanends
	.set	_ZNSt9exceptionD2Ev.maxchanends,0
	.globl	_ZNSt9bad_allocD0Ev.nstackwords
	.weak	_ZNSt9bad_allocD0Ev.nstackwords
	.set	_ZNSt9bad_allocD0Ev.nstackwords,((_ZNSt9bad_allocD1Ev.nstackwords $M _ZdlPvj.nstackwords) + 2)
	.globl	_ZNSt9bad_allocD0Ev.maxcores
	.weak	_ZNSt9bad_allocD0Ev.maxcores
	.set	_ZNSt9bad_allocD0Ev.maxcores,_ZNSt9bad_allocD1Ev.maxcores $M _ZdlPvj.maxcores $M 1
	.globl	_ZNSt9bad_allocD0Ev.maxtimers
	.weak	_ZNSt9bad_allocD0Ev.maxtimers
	.set	_ZNSt9bad_allocD0Ev.maxtimers,_ZNSt9bad_allocD1Ev.maxtimers $M _ZdlPvj.maxtimers $M 0
	.globl	_ZNSt9bad_allocD0Ev.maxchanends
	.weak	_ZNSt9bad_allocD0Ev.maxchanends
	.set	_ZNSt9bad_allocD0Ev.maxchanends,_ZNSt9bad_allocD1Ev.maxchanends $M _ZdlPvj.maxchanends $M 0
	.globl	_ZNKSt9bad_alloc4whatEv.nstackwords
	.weak	_ZNKSt9bad_alloc4whatEv.nstackwords
	.set	_ZNKSt9bad_alloc4whatEv.nstackwords,0
	.globl	_ZNKSt9bad_alloc4whatEv.maxcores
	.weak	_ZNKSt9bad_alloc4whatEv.maxcores
	.set	_ZNKSt9bad_alloc4whatEv.maxcores,1
	.globl	_ZNKSt9bad_alloc4whatEv.maxtimers
	.weak	_ZNKSt9bad_alloc4whatEv.maxtimers
	.set	_ZNKSt9bad_alloc4whatEv.maxtimers,0
	.globl	_ZNKSt9bad_alloc4whatEv.maxchanends
	.weak	_ZNKSt9bad_alloc4whatEv.maxchanends
	.set	_ZNKSt9bad_alloc4whatEv.maxchanends,0
	.globl	_ZNSt9exceptionD0Ev.nstackwords
	.weak	_ZNSt9exceptionD0Ev.nstackwords
	.set	_ZNSt9exceptionD0Ev.nstackwords,((_ZNSt9exceptionD1Ev.nstackwords $M _ZdlPvj.nstackwords) + 2)
	.globl	_ZNSt9exceptionD0Ev.maxcores
	.weak	_ZNSt9exceptionD0Ev.maxcores
	.set	_ZNSt9exceptionD0Ev.maxcores,_ZNSt9exceptionD1Ev.maxcores $M _ZdlPvj.maxcores $M 1
	.globl	_ZNSt9exceptionD0Ev.maxtimers
	.weak	_ZNSt9exceptionD0Ev.maxtimers
	.set	_ZNSt9exceptionD0Ev.maxtimers,_ZNSt9exceptionD1Ev.maxtimers $M _ZdlPvj.maxtimers $M 0
	.globl	_ZNSt9exceptionD0Ev.maxchanends
	.weak	_ZNSt9exceptionD0Ev.maxchanends
	.set	_ZNSt9exceptionD0Ev.maxchanends,_ZNSt9exceptionD1Ev.maxchanends $M _ZdlPvj.maxchanends $M 0
	.globl	_ZNKSt9exception4whatEv.nstackwords
	.weak	_ZNKSt9exception4whatEv.nstackwords
	.set	_ZNKSt9exception4whatEv.nstackwords,0
	.globl	_ZNKSt9exception4whatEv.maxcores
	.weak	_ZNKSt9exception4whatEv.maxcores
	.set	_ZNKSt9exception4whatEv.maxcores,1
	.globl	_ZNKSt9exception4whatEv.maxtimers
	.weak	_ZNKSt9exception4whatEv.maxtimers
	.set	_ZNKSt9exception4whatEv.maxtimers,0
	.globl	_ZNKSt9exception4whatEv.maxchanends
	.weak	_ZNKSt9exception4whatEv.maxchanends
	.set	_ZNKSt9exception4whatEv.maxchanends,0
	.globl	_ZNSt3__122__libcpp_verbose_abortEPKcz.nstackwords
	.weak	_ZNSt3__122__libcpp_verbose_abortEPKcz.nstackwords
	.set	_ZNSt3__122__libcpp_verbose_abortEPKcz.nstackwords,((abort.nstackwords) + 4)
	.globl	_ZNSt3__122__libcpp_verbose_abortEPKcz.maxcores
	.weak	_ZNSt3__122__libcpp_verbose_abortEPKcz.maxcores
	.set	_ZNSt3__122__libcpp_verbose_abortEPKcz.maxcores,abort.maxcores $M 1
	.globl	_ZNSt3__122__libcpp_verbose_abortEPKcz.maxtimers
	.weak	_ZNSt3__122__libcpp_verbose_abortEPKcz.maxtimers
	.set	_ZNSt3__122__libcpp_verbose_abortEPKcz.maxtimers,abort.maxtimers $M 0
	.globl	_ZNSt3__122__libcpp_verbose_abortEPKcz.maxchanends
	.weak	_ZNSt3__122__libcpp_verbose_abortEPKcz.maxchanends
	.set	_ZNSt3__122__libcpp_verbose_abortEPKcz.maxchanends,abort.maxchanends $M 0
	.globl	_ZNSt3__114error_categoryD0Ev.nstackwords
	.weak	_ZNSt3__114error_categoryD0Ev.nstackwords
	.set	_ZNSt3__114error_categoryD0Ev.nstackwords,0
	.globl	_ZNSt3__114error_categoryD0Ev.maxcores
	.weak	_ZNSt3__114error_categoryD0Ev.maxcores
	.set	_ZNSt3__114error_categoryD0Ev.maxcores,1
	.globl	_ZNSt3__114error_categoryD0Ev.maxtimers
	.weak	_ZNSt3__114error_categoryD0Ev.maxtimers
	.set	_ZNSt3__114error_categoryD0Ev.maxtimers,0
	.globl	_ZNSt3__114error_categoryD0Ev.maxchanends
	.weak	_ZNSt3__114error_categoryD0Ev.maxchanends
	.set	_ZNSt3__114error_categoryD0Ev.maxchanends,0
	.globl	_ZNKSt3__114error_category23default_error_conditionEi.nstackwords
	.weak	_ZNKSt3__114error_category23default_error_conditionEi.nstackwords
	.set	_ZNKSt3__114error_category23default_error_conditionEi.nstackwords,0
	.globl	_ZNKSt3__114error_category23default_error_conditionEi.maxcores
	.weak	_ZNKSt3__114error_category23default_error_conditionEi.maxcores
	.set	_ZNKSt3__114error_category23default_error_conditionEi.maxcores,1
	.globl	_ZNKSt3__114error_category23default_error_conditionEi.maxtimers
	.weak	_ZNKSt3__114error_category23default_error_conditionEi.maxtimers
	.set	_ZNKSt3__114error_category23default_error_conditionEi.maxtimers,0
	.globl	_ZNKSt3__114error_category23default_error_conditionEi.maxchanends
	.weak	_ZNKSt3__114error_category23default_error_conditionEi.maxchanends
	.set	_ZNKSt3__114error_category23default_error_conditionEi.maxchanends,0
	.globl	_ZNKSt3__114error_category10equivalentEiRKNS_15error_conditionE.nstackwords
	.weak	_ZNKSt3__114error_category10equivalentEiRKNS_15error_conditionE.nstackwords
	.set	_ZNKSt3__114error_category10equivalentEiRKNS_15error_conditionE.nstackwords,((_ZNKSt3__112_GLOBAL__N_114SystemCategory4nameEv.nstackwords $M _ZNKSt3__112_GLOBAL__N_114SystemCategory7messageEi.nstackwords $M _ZNKSt3__114error_category10equivalentERKNS_10error_codeEi.nstackwords $M _ZNKSt3__114error_category23default_error_conditionEi.nstackwords $M _ZNKSt9bad_alloc4whatEv.nstackwords $M _ZNKSt9exception4whatEv.nstackwords $M _ZNSt3__112_GLOBAL__N_114SystemCategoryD0Ev.nstackwords $M _ZNSt3__114error_categoryD0Ev.nstackwords $M _ZNSt3__114error_categoryD2Ev.nstackwords $M _ZNSt9bad_allocD0Ev.nstackwords $M _ZNSt9exceptionD0Ev.nstackwords) + 4)
	.globl	_ZNKSt3__114error_category10equivalentEiRKNS_15error_conditionE.maxcores
	.weak	_ZNKSt3__114error_category10equivalentEiRKNS_15error_conditionE.maxcores
	.set	_ZNKSt3__114error_category10equivalentEiRKNS_15error_conditionE.maxcores,_ZNKSt3__112_GLOBAL__N_114SystemCategory4nameEv.maxcores $M _ZNKSt3__112_GLOBAL__N_114SystemCategory7messageEi.maxcores $M _ZNKSt3__114error_category10equivalentERKNS_10error_codeEi.maxcores $M _ZNKSt3__114error_category23default_error_conditionEi.maxcores $M _ZNKSt9bad_alloc4whatEv.maxcores $M _ZNKSt9exception4whatEv.maxcores $M _ZNSt3__112_GLOBAL__N_114SystemCategoryD0Ev.maxcores $M _ZNSt3__114error_categoryD0Ev.maxcores $M _ZNSt3__114error_categoryD2Ev.maxcores $M _ZNSt9bad_allocD0Ev.maxcores $M _ZNSt9exceptionD0Ev.maxcores $M 1
	.globl	_ZNKSt3__114error_category10equivalentEiRKNS_15error_conditionE.maxtimers
	.weak	_ZNKSt3__114error_category10equivalentEiRKNS_15error_conditionE.maxtimers
	.set	_ZNKSt3__114error_category10equivalentEiRKNS_15error_conditionE.maxtimers,_ZNKSt3__112_GLOBAL__N_114SystemCategory4nameEv.maxtimers $M _ZNKSt3__112_GLOBAL__N_114SystemCategory7messageEi.maxtimers $M _ZNKSt3__114error_category10equivalentERKNS_10error_codeEi.maxtimers $M _ZNKSt3__114error_category23default_error_conditionEi.maxtimers $M _ZNKSt9bad_alloc4whatEv.maxtimers $M _ZNKSt9exception4whatEv.maxtimers $M _ZNSt3__112_GLOBAL__N_114SystemCategoryD0Ev.maxtimers $M _ZNSt3__114error_categoryD0Ev.maxtimers $M _ZNSt3__114error_categoryD2Ev.maxtimers $M _ZNSt9bad_allocD0Ev.maxtimers $M _ZNSt9exceptionD0Ev.maxtimers $M 0
	.globl	_ZNKSt3__114error_category10equivalentEiRKNS_15error_conditionE.maxchanends
	.weak	_ZNKSt3__114error_category10equivalentEiRKNS_15error_conditionE.maxchanends
	.set	_ZNKSt3__114error_category10equivalentEiRKNS_15error_conditionE.maxchanends,_ZNKSt3__112_GLOBAL__N_114SystemCategory4nameEv.maxchanends $M _ZNKSt3__112_GLOBAL__N_114SystemCategory7messageEi.maxchanends $M _ZNKSt3__114error_category10equivalentERKNS_10error_codeEi.maxchanends $M _ZNKSt3__114error_category23default_error_conditionEi.maxchanends $M _ZNKSt9bad_alloc4whatEv.maxchanends $M _ZNKSt9exception4whatEv.maxchanends $M _ZNSt3__112_GLOBAL__N_114SystemCategoryD0Ev.maxchanends $M _ZNSt3__114error_categoryD0Ev.maxchanends $M _ZNSt3__114error_categoryD2Ev.maxchanends $M _ZNSt9bad_allocD0Ev.maxchanends $M _ZNSt9exceptionD0Ev.maxchanends $M 0
	.globl	_ZNKSt3__114error_category10equivalentERKNS_10error_codeEi.nstackwords
	.weak	_ZNKSt3__114error_category10equivalentERKNS_10error_codeEi.nstackwords
	.set	_ZNKSt3__114error_category10equivalentERKNS_10error_codeEi.nstackwords,0
	.globl	_ZNKSt3__114error_category10equivalentERKNS_10error_codeEi.maxcores
	.weak	_ZNKSt3__114error_category10equivalentERKNS_10error_codeEi.maxcores
	.set	_ZNKSt3__114error_category10equivalentERKNS_10error_codeEi.maxcores,1
	.globl	_ZNKSt3__114error_category10equivalentERKNS_10error_codeEi.maxtimers
	.weak	_ZNKSt3__114error_category10equivalentERKNS_10error_codeEi.maxtimers
	.set	_ZNKSt3__114error_category10equivalentERKNS_10error_codeEi.maxtimers,0
	.globl	_ZNKSt3__114error_category10equivalentERKNS_10error_codeEi.maxchanends
	.weak	_ZNKSt3__114error_category10equivalentERKNS_10error_codeEi.maxchanends
	.set	_ZNKSt3__114error_category10equivalentERKNS_10error_codeEi.maxchanends,0
	.globl	_ZNSt3__115system_categoryEv.nstackwords
	.weak	_ZNSt3__115system_categoryEv.nstackwords
	.set	_ZNSt3__115system_categoryEv.nstackwords,0
	.globl	_ZNSt3__115system_categoryEv.maxcores
	.weak	_ZNSt3__115system_categoryEv.maxcores
	.set	_ZNSt3__115system_categoryEv.maxcores,1
	.globl	_ZNSt3__115system_categoryEv.maxtimers
	.weak	_ZNSt3__115system_categoryEv.maxtimers
	.set	_ZNSt3__115system_categoryEv.maxtimers,0
	.globl	_ZNSt3__115system_categoryEv.maxchanends
	.weak	_ZNSt3__115system_categoryEv.maxchanends
	.set	_ZNSt3__115system_categoryEv.maxchanends,0
	.globl	_ZNSt3__114error_categoryD2Ev.nstackwords
	.weak	_ZNSt3__114error_categoryD2Ev.nstackwords
	.set	_ZNSt3__114error_categoryD2Ev.nstackwords,0
	.globl	_ZNSt3__114error_categoryD2Ev.maxcores
	.weak	_ZNSt3__114error_categoryD2Ev.maxcores
	.set	_ZNSt3__114error_categoryD2Ev.maxcores,1
	.globl	_ZNSt3__114error_categoryD2Ev.maxtimers
	.weak	_ZNSt3__114error_categoryD2Ev.maxtimers
	.set	_ZNSt3__114error_categoryD2Ev.maxtimers,0
	.globl	_ZNSt3__114error_categoryD2Ev.maxchanends
	.weak	_ZNSt3__114error_categoryD2Ev.maxchanends
	.set	_ZNSt3__114error_categoryD2Ev.maxchanends,0
	.globl	_ZNSt3__112_GLOBAL__N_114SystemCategoryD0Ev.nstackwords
	.weak	_ZNSt3__112_GLOBAL__N_114SystemCategoryD0Ev.nstackwords
	.set	_ZNSt3__112_GLOBAL__N_114SystemCategoryD0Ev.nstackwords,((_ZNSt3__114error_categoryD2Ev.nstackwords $M _ZdlPvj.nstackwords) + 2)
	.globl	_ZNSt3__112_GLOBAL__N_114SystemCategoryD0Ev.maxcores
	.weak	_ZNSt3__112_GLOBAL__N_114SystemCategoryD0Ev.maxcores
	.set	_ZNSt3__112_GLOBAL__N_114SystemCategoryD0Ev.maxcores,_ZNSt3__114error_categoryD2Ev.maxcores $M _ZdlPvj.maxcores $M 1
	.globl	_ZNSt3__112_GLOBAL__N_114SystemCategoryD0Ev.maxtimers
	.weak	_ZNSt3__112_GLOBAL__N_114SystemCategoryD0Ev.maxtimers
	.set	_ZNSt3__112_GLOBAL__N_114SystemCategoryD0Ev.maxtimers,_ZNSt3__114error_categoryD2Ev.maxtimers $M _ZdlPvj.maxtimers $M 0
	.globl	_ZNSt3__112_GLOBAL__N_114SystemCategoryD0Ev.maxchanends
	.weak	_ZNSt3__112_GLOBAL__N_114SystemCategoryD0Ev.maxchanends
	.set	_ZNSt3__112_GLOBAL__N_114SystemCategoryD0Ev.maxchanends,_ZNSt3__114error_categoryD2Ev.maxchanends $M _ZdlPvj.maxchanends $M 0
	.globl	_ZNKSt3__112_GLOBAL__N_114SystemCategory4nameEv.nstackwords
	.weak	_ZNKSt3__112_GLOBAL__N_114SystemCategory4nameEv.nstackwords
	.set	_ZNKSt3__112_GLOBAL__N_114SystemCategory4nameEv.nstackwords,0
	.globl	_ZNKSt3__112_GLOBAL__N_114SystemCategory4nameEv.maxcores
	.weak	_ZNKSt3__112_GLOBAL__N_114SystemCategory4nameEv.maxcores
	.set	_ZNKSt3__112_GLOBAL__N_114SystemCategory4nameEv.maxcores,1
	.globl	_ZNKSt3__112_GLOBAL__N_114SystemCategory4nameEv.maxtimers
	.weak	_ZNKSt3__112_GLOBAL__N_114SystemCategory4nameEv.maxtimers
	.set	_ZNKSt3__112_GLOBAL__N_114SystemCategory4nameEv.maxtimers,0
	.globl	_ZNKSt3__112_GLOBAL__N_114SystemCategory4nameEv.maxchanends
	.weak	_ZNKSt3__112_GLOBAL__N_114SystemCategory4nameEv.maxchanends
	.set	_ZNKSt3__112_GLOBAL__N_114SystemCategory4nameEv.maxchanends,0
	.globl	_ZNKSt3__112_GLOBAL__N_114SystemCategory7messageEi.nstackwords
	.weak	_ZNKSt3__112_GLOBAL__N_114SystemCategory7messageEi.nstackwords
	.set	_ZNKSt3__112_GLOBAL__N_114SystemCategory7messageEi.nstackwords,0
	.globl	_ZNKSt3__112_GLOBAL__N_114SystemCategory7messageEi.maxcores
	.weak	_ZNKSt3__112_GLOBAL__N_114SystemCategory7messageEi.maxcores
	.set	_ZNKSt3__112_GLOBAL__N_114SystemCategory7messageEi.maxcores,1
	.globl	_ZNKSt3__112_GLOBAL__N_114SystemCategory7messageEi.maxtimers
	.weak	_ZNKSt3__112_GLOBAL__N_114SystemCategory7messageEi.maxtimers
	.set	_ZNKSt3__112_GLOBAL__N_114SystemCategory7messageEi.maxtimers,0
	.globl	_ZNKSt3__112_GLOBAL__N_114SystemCategory7messageEi.maxchanends
	.weak	_ZNKSt3__112_GLOBAL__N_114SystemCategory7messageEi.maxchanends
	.set	_ZNKSt3__112_GLOBAL__N_114SystemCategory7messageEi.maxchanends,0
	.globl	_ZNSt3__120__throw_length_errorB8nn200100EPKc.nstackwords
	.weak	_ZNSt3__120__throw_length_errorB8nn200100EPKc.nstackwords
	.set	_ZNSt3__120__throw_length_errorB8nn200100EPKc.nstackwords,((_ZNSt3__122__libcpp_verbose_abortEPKcz.nstackwords) + 2)
	.globl	_ZNSt3__120__throw_length_errorB8nn200100EPKc.maxcores
	.weak	_ZNSt3__120__throw_length_errorB8nn200100EPKc.maxcores
	.set	_ZNSt3__120__throw_length_errorB8nn200100EPKc.maxcores,_ZNSt3__122__libcpp_verbose_abortEPKcz.maxcores $M 1
	.globl	_ZNSt3__120__throw_length_errorB8nn200100EPKc.maxtimers
	.weak	_ZNSt3__120__throw_length_errorB8nn200100EPKc.maxtimers
	.set	_ZNSt3__120__throw_length_errorB8nn200100EPKc.maxtimers,_ZNSt3__122__libcpp_verbose_abortEPKcz.maxtimers $M 0
	.globl	_ZNSt3__120__throw_length_errorB8nn200100EPKc.maxchanends
	.weak	_ZNSt3__120__throw_length_errorB8nn200100EPKc.maxchanends
	.set	_ZNSt3__120__throw_length_errorB8nn200100EPKc.maxchanends,_ZNSt3__122__libcpp_verbose_abortEPKcz.maxchanends $M 0
	.globl	_ZNSt3__112basic_stringIcNS_11char_traitsIcEENS_9allocatorIcEEEC1ERKS5_.nstackwords
	.weak	_ZNSt3__112basic_stringIcNS_11char_traitsIcEENS_9allocatorIcEEEC1ERKS5_.nstackwords
	.set	_ZNSt3__112basic_stringIcNS_11char_traitsIcEENS_9allocatorIcEEEC1ERKS5_.nstackwords,_ZNSt3__112basic_stringIcNS_11char_traitsIcEENS_9allocatorIcEEEC2ERKS5_.nstackwords
	.globl	_ZNSt3__112basic_stringIcNS_11char_traitsIcEENS_9allocatorIcEEEC1ERKS5_.maxcores
	.weak	_ZNSt3__112basic_stringIcNS_11char_traitsIcEENS_9allocatorIcEEEC1ERKS5_.maxcores
	.set	_ZNSt3__112basic_stringIcNS_11char_traitsIcEENS_9allocatorIcEEEC1ERKS5_.maxcores,_ZNSt3__112basic_stringIcNS_11char_traitsIcEENS_9allocatorIcEEEC2ERKS5_.maxcores
	.globl	_ZNSt3__112basic_stringIcNS_11char_traitsIcEENS_9allocatorIcEEEC1ERKS5_.maxtimers
	.weak	_ZNSt3__112basic_stringIcNS_11char_traitsIcEENS_9allocatorIcEEEC1ERKS5_.maxtimers
	.set	_ZNSt3__112basic_stringIcNS_11char_traitsIcEENS_9allocatorIcEEEC1ERKS5_.maxtimers,_ZNSt3__112basic_stringIcNS_11char_traitsIcEENS_9allocatorIcEEEC2ERKS5_.maxtimers
	.globl	_ZNSt3__112basic_stringIcNS_11char_traitsIcEENS_9allocatorIcEEEC1ERKS5_.maxchanends
	.weak	_ZNSt3__112basic_stringIcNS_11char_traitsIcEENS_9allocatorIcEEEC1ERKS5_.maxchanends
	.set	_ZNSt3__112basic_stringIcNS_11char_traitsIcEENS_9allocatorIcEEEC1ERKS5_.maxchanends,_ZNSt3__112basic_stringIcNS_11char_traitsIcEENS_9allocatorIcEEEC2ERKS5_.maxchanends
	.globl	_ZNSt3__112basic_stringIcNS_11char_traitsIcEENS_9allocatorIcEEED1Ev.nstackwords
	.weak	_ZNSt3__112basic_stringIcNS_11char_traitsIcEENS_9allocatorIcEEED1Ev.nstackwords
	.set	_ZNSt3__112basic_stringIcNS_11char_traitsIcEENS_9allocatorIcEEED1Ev.nstackwords,_ZNSt3__112basic_stringIcNS_11char_traitsIcEENS_9allocatorIcEEED2Ev.nstackwords
	.globl	_ZNSt3__112basic_stringIcNS_11char_traitsIcEENS_9allocatorIcEEED1Ev.maxcores
	.weak	_ZNSt3__112basic_stringIcNS_11char_traitsIcEENS_9allocatorIcEEED1Ev.maxcores
	.set	_ZNSt3__112basic_stringIcNS_11char_traitsIcEENS_9allocatorIcEEED1Ev.maxcores,_ZNSt3__112basic_stringIcNS_11char_traitsIcEENS_9allocatorIcEEED2Ev.maxcores
	.globl	_ZNSt3__112basic_stringIcNS_11char_traitsIcEENS_9allocatorIcEEED1Ev.maxtimers
	.weak	_ZNSt3__112basic_stringIcNS_11char_traitsIcEENS_9allocatorIcEEED1Ev.maxtimers
	.set	_ZNSt3__112basic_stringIcNS_11char_traitsIcEENS_9allocatorIcEEED1Ev.maxtimers,_ZNSt3__112basic_stringIcNS_11char_traitsIcEENS_9allocatorIcEEED2Ev.maxtimers
	.globl	_ZNSt3__112basic_stringIcNS_11char_traitsIcEENS_9allocatorIcEEED1Ev.maxchanends
	.weak	_ZNSt3__112basic_stringIcNS_11char_traitsIcEENS_9allocatorIcEEED1Ev.maxchanends
	.set	_ZNSt3__112basic_stringIcNS_11char_traitsIcEENS_9allocatorIcEEED1Ev.maxchanends,_ZNSt3__112basic_stringIcNS_11char_traitsIcEENS_9allocatorIcEEED2Ev.maxchanends
	.globl	_ZNSt9bad_allocC1Ev.nstackwords
	.weak	_ZNSt9bad_allocC1Ev.nstackwords
	.set	_ZNSt9bad_allocC1Ev.nstackwords,_ZNSt9bad_allocC2Ev.nstackwords
	.globl	_ZNSt9bad_allocC1Ev.maxcores
	.weak	_ZNSt9bad_allocC1Ev.maxcores
	.set	_ZNSt9bad_allocC1Ev.maxcores,_ZNSt9bad_allocC2Ev.maxcores
	.globl	_ZNSt9bad_allocC1Ev.maxtimers
	.weak	_ZNSt9bad_allocC1Ev.maxtimers
	.set	_ZNSt9bad_allocC1Ev.maxtimers,_ZNSt9bad_allocC2Ev.maxtimers
	.globl	_ZNSt9bad_allocC1Ev.maxchanends
	.weak	_ZNSt9bad_allocC1Ev.maxchanends
	.set	_ZNSt9bad_allocC1Ev.maxchanends,_ZNSt9bad_allocC2Ev.maxchanends
	.globl	_ZNSt9bad_allocD1Ev.nstackwords
	.weak	_ZNSt9bad_allocD1Ev.nstackwords
	.set	_ZNSt9bad_allocD1Ev.nstackwords,_ZNSt9bad_allocD2Ev.nstackwords
	.globl	_ZNSt9bad_allocD1Ev.maxcores
	.weak	_ZNSt9bad_allocD1Ev.maxcores
	.set	_ZNSt9bad_allocD1Ev.maxcores,_ZNSt9bad_allocD2Ev.maxcores
	.globl	_ZNSt9bad_allocD1Ev.maxtimers
	.weak	_ZNSt9bad_allocD1Ev.maxtimers
	.set	_ZNSt9bad_allocD1Ev.maxtimers,_ZNSt9bad_allocD2Ev.maxtimers
	.globl	_ZNSt9bad_allocD1Ev.maxchanends
	.weak	_ZNSt9bad_allocD1Ev.maxchanends
	.set	_ZNSt9bad_allocD1Ev.maxchanends,_ZNSt9bad_allocD2Ev.maxchanends
	.globl	_ZNSt9exceptionD1Ev.nstackwords
	.weak	_ZNSt9exceptionD1Ev.nstackwords
	.set	_ZNSt9exceptionD1Ev.nstackwords,_ZNSt9exceptionD2Ev.nstackwords
	.globl	_ZNSt9exceptionD1Ev.maxcores
	.weak	_ZNSt9exceptionD1Ev.maxcores
	.set	_ZNSt9exceptionD1Ev.maxcores,_ZNSt9exceptionD2Ev.maxcores
	.globl	_ZNSt9exceptionD1Ev.maxtimers
	.weak	_ZNSt9exceptionD1Ev.maxtimers
	.set	_ZNSt9exceptionD1Ev.maxtimers,_ZNSt9exceptionD2Ev.maxtimers
	.globl	_ZNSt9exceptionD1Ev.maxchanends
	.weak	_ZNSt9exceptionD1Ev.maxchanends
	.set	_ZNSt9exceptionD1Ev.maxchanends,_ZNSt9exceptionD2Ev.maxchanends
	.globl	_ZNSt3__114error_categoryD1Ev.nstackwords
	.weak	_ZNSt3__114error_categoryD1Ev.nstackwords
	.set	_ZNSt3__114error_categoryD1Ev.nstackwords,_ZNSt3__114error_categoryD2Ev.nstackwords
	.globl	_ZNSt3__114error_categoryD1Ev.maxcores
	.weak	_ZNSt3__114error_categoryD1Ev.maxcores
	.set	_ZNSt3__114error_categoryD1Ev.maxcores,_ZNSt3__114error_categoryD2Ev.maxcores
	.globl	_ZNSt3__114error_categoryD1Ev.maxtimers
	.weak	_ZNSt3__114error_categoryD1Ev.maxtimers
	.set	_ZNSt3__114error_categoryD1Ev.maxtimers,_ZNSt3__114error_categoryD2Ev.maxtimers
	.globl	_ZNSt3__114error_categoryD1Ev.maxchanends
	.weak	_ZNSt3__114error_categoryD1Ev.maxchanends
	.set	_ZNSt3__114error_categoryD1Ev.maxchanends,_ZNSt3__114error_categoryD2Ev.maxchanends
