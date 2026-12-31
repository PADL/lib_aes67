	.issue_mode single
	.file	"buffer_error.cpp"
	.text
	.globl	_ZNK9statusbar19BufferErrorCategory7messageEi
	.p2align	1
	.type	_ZNK9statusbar19BufferErrorCategory7messageEi,@function
	.cc_top _ZNK9statusbar19BufferErrorCategory7messageEi.function,_ZNK9statusbar19BufferErrorCategory7messageEi
	.p2align 2
_ZNK9statusbar19BufferErrorCategory7messageEi:
	ENTSP_lu6 2
	sub r2, r2, 1
	ldc r1, 2
	lsu r3, r1, r2
	ldaw r11, cp[.L.str.3]
	mov r1, r11
	bt r3, .LBB0_2
	ldaw r11, cp[.Lswitch.table._ZNK9statusbar19BufferErrorCategory7messageEi]
	ldw r1, r11[r2]
.LBB0_2:
	bl _ZNSt3__112basic_stringIcNS_11char_traitsIcEENS_9allocatorIcEEEC2B8nn200100ILi0EEEPKc
	retsp 2
	.cc_bottom _ZNK9statusbar19BufferErrorCategory7messageEi.function
.Lfunc_end0:
	.size	_ZNK9statusbar19BufferErrorCategory7messageEi, .Lfunc_end0-_ZNK9statusbar19BufferErrorCategory7messageEi

	.weak	_ZNSt3__112basic_stringIcNS_11char_traitsIcEENS_9allocatorIcEEEC2B8nn200100ILi0EEEPKc
	.p2align	1
	.type	_ZNSt3__112basic_stringIcNS_11char_traitsIcEENS_9allocatorIcEEEC2B8nn200100ILi0EEEPKc,@function
	.cc_top _ZNSt3__112basic_stringIcNS_11char_traitsIcEENS_9allocatorIcEEEC2B8nn200100ILi0EEEPKc.function,_ZNSt3__112basic_stringIcNS_11char_traitsIcEENS_9allocatorIcEEEC2B8nn200100ILi0EEEPKc
	.p2align 2
_ZNSt3__112basic_stringIcNS_11char_traitsIcEENS_9allocatorIcEEEC2B8nn200100ILi0EEEPKc:
	ENTSP_lu6 4
	stw r4, sp[2]
	stw r5, sp[1]
	mov r4, r1
	mov r5, r0
	mov r0, r4
	bl strlen
	mov r2, r0
	mov r0, r5
	mov r1, r4
	bl _ZNSt3__112basic_stringIcNS_11char_traitsIcEENS_9allocatorIcEEE6__initEPKcj
	ldw r5, sp[1]
	ldw r4, sp[2]
	retsp 4
	.cc_bottom _ZNSt3__112basic_stringIcNS_11char_traitsIcEENS_9allocatorIcEEEC2B8nn200100ILi0EEEPKc.function
.Lfunc_end1:
	.size	_ZNSt3__112basic_stringIcNS_11char_traitsIcEENS_9allocatorIcEEEC2B8nn200100ILi0EEEPKc, .Lfunc_end1-_ZNSt3__112basic_stringIcNS_11char_traitsIcEENS_9allocatorIcEEEC2B8nn200100ILi0EEEPKc

	.globl	_ZN9statusbar21buffer_error_categoryEv
	.p2align	1
	.type	_ZN9statusbar21buffer_error_categoryEv,@function
	.cc_top _ZN9statusbar21buffer_error_categoryEv.function,_ZN9statusbar21buffer_error_categoryEv
	.p2align 2
_ZN9statusbar21buffer_error_categoryEv:
	ENTSP_lu6 0
	ldaw r11, cp[_ZZN9statusbar21buffer_error_categoryEvE8instance]
	mov r0, r11
	retsp 0
	.cc_bottom _ZN9statusbar21buffer_error_categoryEv.function
.Lfunc_end2:
	.size	_ZN9statusbar21buffer_error_categoryEv, .Lfunc_end2-_ZN9statusbar21buffer_error_categoryEv

	.globl	_ZN9statusbar15make_error_codeENS_11BufferErrorE
	.p2align	1
	.type	_ZN9statusbar15make_error_codeENS_11BufferErrorE,@function
	.cc_top _ZN9statusbar15make_error_codeENS_11BufferErrorE.function,_ZN9statusbar15make_error_codeENS_11BufferErrorE
	.p2align 2
_ZN9statusbar15make_error_codeENS_11BufferErrorE:
	ENTSP_lu6 0
	stw r1, r0[0]
	ldaw r11, cp[_ZZN9statusbar21buffer_error_categoryEvE8instance]
	stw r11, r0[1]
	retsp 0
	.cc_bottom _ZN9statusbar15make_error_codeENS_11BufferErrorE.function
.Lfunc_end3:
	.size	_ZN9statusbar15make_error_codeENS_11BufferErrorE, .Lfunc_end3-_ZN9statusbar15make_error_codeENS_11BufferErrorE

	.weak	_ZN9statusbar19BufferErrorCategoryD0Ev
	.p2align	1
	.type	_ZN9statusbar19BufferErrorCategoryD0Ev,@function
	.cc_top _ZN9statusbar19BufferErrorCategoryD0Ev.function,_ZN9statusbar19BufferErrorCategoryD0Ev
	.p2align 2
_ZN9statusbar19BufferErrorCategoryD0Ev:
	ENTSP_lu6 2
	stw r4, sp[1]
	mov r4, r0
	bl _ZNSt3__114error_categoryD2Ev
	ldc r1, 4
	mov r0, r4
	bl _ZdlPvj
	ldw r4, sp[1]
	retsp 2
	.cc_bottom _ZN9statusbar19BufferErrorCategoryD0Ev.function
.Lfunc_end4:
	.size	_ZN9statusbar19BufferErrorCategoryD0Ev, .Lfunc_end4-_ZN9statusbar19BufferErrorCategoryD0Ev

	.weak	_ZNK9statusbar19BufferErrorCategory4nameEv
	.p2align	1
	.type	_ZNK9statusbar19BufferErrorCategory4nameEv,@function
	.cc_top _ZNK9statusbar19BufferErrorCategory4nameEv.function,_ZNK9statusbar19BufferErrorCategory4nameEv
	.p2align 2
_ZNK9statusbar19BufferErrorCategory4nameEv:
	ENTSP_lu6 0
	ldaw r11, cp[.L.str.7]
	mov r0, r11
	retsp 0
	.cc_bottom _ZNK9statusbar19BufferErrorCategory4nameEv.function
.Lfunc_end5:
	.size	_ZNK9statusbar19BufferErrorCategory4nameEv, .Lfunc_end5-_ZNK9statusbar19BufferErrorCategory4nameEv

	.section	.cp.rodata.string,"aMSc",@progbits
	.cc_top .L.str.data,.L.str
	.p2align	2
	.type	.L.str,@object
	.size	.L.str, 29
.L.str:
.asciiz"Insufficient space in buffer"
	.cc_bottom .L.str.data
	.cc_top .L.str.1.data,.L.str.1
	.p2align	2
	.type	.L.str.1,@object
	.size	.L.str.1, 15
.L.str.1:
.asciiz"Invalid offset"
	.cc_bottom .L.str.1.data
	.cc_top .L.str.2.data,.L.str.2
	.p2align	2
	.type	.L.str.2,@object
	.size	.L.str.2, 28
.L.str.2:
.asciiz"Insufficient data in buffer"
	.cc_bottom .L.str.2.data
	.cc_top .L.str.3.data,.L.str.3
	.p2align	2
	.type	.L.str.3,@object
	.size	.L.str.3, 21
.L.str.3:
.asciiz"Unknown buffer error"
	.cc_bottom .L.str.3.data
	.section	.cp.rodata,"ac",@progbits
	.cc_top _ZZN9statusbar21buffer_error_categoryEvE8instance.data,_ZZN9statusbar21buffer_error_categoryEvE8instance
	.p2align	2
	.type	_ZZN9statusbar21buffer_error_categoryEvE8instance,@object
	.size	_ZZN9statusbar21buffer_error_categoryEvE8instance, 4
_ZZN9statusbar21buffer_error_categoryEvE8instance:
	.long	_ZTVN9statusbar19BufferErrorCategoryE+8
	.cc_bottom _ZZN9statusbar21buffer_error_categoryEvE8instance.data
	.section	.dp.rodata,"awd",@progbits
	.cc_top _ZTVN9statusbar19BufferErrorCategoryE.data,_ZTVN9statusbar19BufferErrorCategoryE
	.globl	_ZTVN9statusbar19BufferErrorCategoryE
	.p2align	2
	.type	_ZTVN9statusbar19BufferErrorCategoryE,@object
	.size	_ZTVN9statusbar19BufferErrorCategoryE, 36
_ZTVN9statusbar19BufferErrorCategoryE:
	.long	0
	.long	0
	.long	_ZNSt3__114error_categoryD2Ev
	.long	_ZN9statusbar19BufferErrorCategoryD0Ev
	.long	_ZNK9statusbar19BufferErrorCategory4nameEv
	.long	_ZNKSt3__114error_category23default_error_conditionEi
	.long	_ZNKSt3__114error_category10equivalentEiRKNS_15error_conditionE
	.long	_ZNKSt3__114error_category10equivalentERKNS_10error_codeEi
	.long	_ZNK9statusbar19BufferErrorCategory7messageEi
	.cc_bottom _ZTVN9statusbar19BufferErrorCategoryE.data
	.section	.cp.rodata.string,"aMSc",@progbits
	.cc_top .L.str.7.data,.L.str.7
	.p2align	2
	.type	.L.str.7,@object
	.size	.L.str.7, 17
.L.str.7:
.asciiz"statusbar.buffer"
	.cc_bottom .L.str.7.data
	.section	.cp.rodata,"ac",@progbits
	.cc_top .Lswitch.table._ZNK9statusbar19BufferErrorCategory7messageEi.data,.Lswitch.table._ZNK9statusbar19BufferErrorCategory7messageEi
	.p2align	2
	.type	.Lswitch.table._ZNK9statusbar19BufferErrorCategory7messageEi,@object
	.size	.Lswitch.table._ZNK9statusbar19BufferErrorCategory7messageEi, 12
.Lswitch.table._ZNK9statusbar19BufferErrorCategory7messageEi:
	.long	.L.str
	.long	.L.str.1
	.long	.L.str.2
	.cc_bottom .Lswitch.table._ZNK9statusbar19BufferErrorCategory7messageEi.data
	.globl	_ZNK9statusbar19BufferErrorCategory7messageEi.nstackwords
	.weak	_ZNK9statusbar19BufferErrorCategory7messageEi.nstackwords
	.set	_ZNK9statusbar19BufferErrorCategory7messageEi.nstackwords,((_ZNSt3__112basic_stringIcNS_11char_traitsIcEENS_9allocatorIcEEEC2B8nn200100ILi0EEEPKc.nstackwords) + 2)
	.globl	_ZNK9statusbar19BufferErrorCategory7messageEi.maxcores
	.weak	_ZNK9statusbar19BufferErrorCategory7messageEi.maxcores
	.set	_ZNK9statusbar19BufferErrorCategory7messageEi.maxcores,_ZNSt3__112basic_stringIcNS_11char_traitsIcEENS_9allocatorIcEEEC2B8nn200100ILi0EEEPKc.maxcores $M 1
	.globl	_ZNK9statusbar19BufferErrorCategory7messageEi.maxtimers
	.weak	_ZNK9statusbar19BufferErrorCategory7messageEi.maxtimers
	.set	_ZNK9statusbar19BufferErrorCategory7messageEi.maxtimers,_ZNSt3__112basic_stringIcNS_11char_traitsIcEENS_9allocatorIcEEEC2B8nn200100ILi0EEEPKc.maxtimers $M 0
	.globl	_ZNK9statusbar19BufferErrorCategory7messageEi.maxchanends
	.weak	_ZNK9statusbar19BufferErrorCategory7messageEi.maxchanends
	.set	_ZNK9statusbar19BufferErrorCategory7messageEi.maxchanends,_ZNSt3__112basic_stringIcNS_11char_traitsIcEENS_9allocatorIcEEEC2B8nn200100ILi0EEEPKc.maxchanends $M 0
	.globl	_ZNSt3__112basic_stringIcNS_11char_traitsIcEENS_9allocatorIcEEEC2B8nn200100ILi0EEEPKc.nstackwords
	.weak	_ZNSt3__112basic_stringIcNS_11char_traitsIcEENS_9allocatorIcEEEC2B8nn200100ILi0EEEPKc.nstackwords
	.set	_ZNSt3__112basic_stringIcNS_11char_traitsIcEENS_9allocatorIcEEEC2B8nn200100ILi0EEEPKc.nstackwords,((_ZNSt3__112basic_stringIcNS_11char_traitsIcEENS_9allocatorIcEEE6__initEPKcj.nstackwords $M strlen.nstackwords) + 4)
	.globl	_ZNSt3__112basic_stringIcNS_11char_traitsIcEENS_9allocatorIcEEEC2B8nn200100ILi0EEEPKc.maxcores
	.weak	_ZNSt3__112basic_stringIcNS_11char_traitsIcEENS_9allocatorIcEEEC2B8nn200100ILi0EEEPKc.maxcores
	.set	_ZNSt3__112basic_stringIcNS_11char_traitsIcEENS_9allocatorIcEEEC2B8nn200100ILi0EEEPKc.maxcores,_ZNSt3__112basic_stringIcNS_11char_traitsIcEENS_9allocatorIcEEE6__initEPKcj.maxcores $M strlen.maxcores $M 1
	.globl	_ZNSt3__112basic_stringIcNS_11char_traitsIcEENS_9allocatorIcEEEC2B8nn200100ILi0EEEPKc.maxtimers
	.weak	_ZNSt3__112basic_stringIcNS_11char_traitsIcEENS_9allocatorIcEEEC2B8nn200100ILi0EEEPKc.maxtimers
	.set	_ZNSt3__112basic_stringIcNS_11char_traitsIcEENS_9allocatorIcEEEC2B8nn200100ILi0EEEPKc.maxtimers,_ZNSt3__112basic_stringIcNS_11char_traitsIcEENS_9allocatorIcEEE6__initEPKcj.maxtimers $M strlen.maxtimers $M 0
	.globl	_ZNSt3__112basic_stringIcNS_11char_traitsIcEENS_9allocatorIcEEEC2B8nn200100ILi0EEEPKc.maxchanends
	.weak	_ZNSt3__112basic_stringIcNS_11char_traitsIcEENS_9allocatorIcEEEC2B8nn200100ILi0EEEPKc.maxchanends
	.set	_ZNSt3__112basic_stringIcNS_11char_traitsIcEENS_9allocatorIcEEEC2B8nn200100ILi0EEEPKc.maxchanends,_ZNSt3__112basic_stringIcNS_11char_traitsIcEENS_9allocatorIcEEE6__initEPKcj.maxchanends $M strlen.maxchanends $M 0
	.globl	_ZN9statusbar21buffer_error_categoryEv.nstackwords
	.weak	_ZN9statusbar21buffer_error_categoryEv.nstackwords
	.set	_ZN9statusbar21buffer_error_categoryEv.nstackwords,0
	.globl	_ZN9statusbar21buffer_error_categoryEv.maxcores
	.weak	_ZN9statusbar21buffer_error_categoryEv.maxcores
	.set	_ZN9statusbar21buffer_error_categoryEv.maxcores,1
	.globl	_ZN9statusbar21buffer_error_categoryEv.maxtimers
	.weak	_ZN9statusbar21buffer_error_categoryEv.maxtimers
	.set	_ZN9statusbar21buffer_error_categoryEv.maxtimers,0
	.globl	_ZN9statusbar21buffer_error_categoryEv.maxchanends
	.weak	_ZN9statusbar21buffer_error_categoryEv.maxchanends
	.set	_ZN9statusbar21buffer_error_categoryEv.maxchanends,0
	.globl	_ZN9statusbar15make_error_codeENS_11BufferErrorE.nstackwords
	.weak	_ZN9statusbar15make_error_codeENS_11BufferErrorE.nstackwords
	.set	_ZN9statusbar15make_error_codeENS_11BufferErrorE.nstackwords,0
	.globl	_ZN9statusbar15make_error_codeENS_11BufferErrorE.maxcores
	.weak	_ZN9statusbar15make_error_codeENS_11BufferErrorE.maxcores
	.set	_ZN9statusbar15make_error_codeENS_11BufferErrorE.maxcores,1
	.globl	_ZN9statusbar15make_error_codeENS_11BufferErrorE.maxtimers
	.weak	_ZN9statusbar15make_error_codeENS_11BufferErrorE.maxtimers
	.set	_ZN9statusbar15make_error_codeENS_11BufferErrorE.maxtimers,0
	.globl	_ZN9statusbar15make_error_codeENS_11BufferErrorE.maxchanends
	.weak	_ZN9statusbar15make_error_codeENS_11BufferErrorE.maxchanends
	.set	_ZN9statusbar15make_error_codeENS_11BufferErrorE.maxchanends,0
	.globl	_ZN9statusbar19BufferErrorCategoryD0Ev.nstackwords
	.weak	_ZN9statusbar19BufferErrorCategoryD0Ev.nstackwords
	.set	_ZN9statusbar19BufferErrorCategoryD0Ev.nstackwords,((_ZNSt3__114error_categoryD2Ev.nstackwords $M _ZdlPvj.nstackwords) + 2)
	.globl	_ZN9statusbar19BufferErrorCategoryD0Ev.maxcores
	.weak	_ZN9statusbar19BufferErrorCategoryD0Ev.maxcores
	.set	_ZN9statusbar19BufferErrorCategoryD0Ev.maxcores,_ZNSt3__114error_categoryD2Ev.maxcores $M _ZdlPvj.maxcores $M 1
	.globl	_ZN9statusbar19BufferErrorCategoryD0Ev.maxtimers
	.weak	_ZN9statusbar19BufferErrorCategoryD0Ev.maxtimers
	.set	_ZN9statusbar19BufferErrorCategoryD0Ev.maxtimers,_ZNSt3__114error_categoryD2Ev.maxtimers $M _ZdlPvj.maxtimers $M 0
	.globl	_ZN9statusbar19BufferErrorCategoryD0Ev.maxchanends
	.weak	_ZN9statusbar19BufferErrorCategoryD0Ev.maxchanends
	.set	_ZN9statusbar19BufferErrorCategoryD0Ev.maxchanends,_ZNSt3__114error_categoryD2Ev.maxchanends $M _ZdlPvj.maxchanends $M 0
	.globl	_ZNK9statusbar19BufferErrorCategory4nameEv.nstackwords
	.weak	_ZNK9statusbar19BufferErrorCategory4nameEv.nstackwords
	.set	_ZNK9statusbar19BufferErrorCategory4nameEv.nstackwords,0
	.globl	_ZNK9statusbar19BufferErrorCategory4nameEv.maxcores
	.weak	_ZNK9statusbar19BufferErrorCategory4nameEv.maxcores
	.set	_ZNK9statusbar19BufferErrorCategory4nameEv.maxcores,1
	.globl	_ZNK9statusbar19BufferErrorCategory4nameEv.maxtimers
	.weak	_ZNK9statusbar19BufferErrorCategory4nameEv.maxtimers
	.set	_ZNK9statusbar19BufferErrorCategory4nameEv.maxtimers,0
	.globl	_ZNK9statusbar19BufferErrorCategory4nameEv.maxchanends
	.weak	_ZNK9statusbar19BufferErrorCategory4nameEv.maxchanends
	.set	_ZNK9statusbar19BufferErrorCategory4nameEv.maxchanends,0
