	.issue_mode single
	.file	"sdp_error.cpp"
	.text
	.globl	_ZNK4padl3sdp16SdpErrorCategory7messageEi
	.p2align	1
	.type	_ZNK4padl3sdp16SdpErrorCategory7messageEi,@function
	.cc_top _ZNK4padl3sdp16SdpErrorCategory7messageEi.function,_ZNK4padl3sdp16SdpErrorCategory7messageEi
	.p2align 2
_ZNK4padl3sdp16SdpErrorCategory7messageEi:
	ENTSP_lu6 2
	sub r2, r2, 1
	ldc r1, 5
	lsu r3, r1, r2
	ldaw r11, cp[.L.str.6]
	mov r1, r11
	bt r3, .LBB0_2
	ldaw r11, cp[.Lswitch.table._ZNK4padl3sdp16SdpErrorCategory7messageEi]
	ldw r1, r11[r2]
.LBB0_2:
	bl _ZNSt3__112basic_stringIcNS_11char_traitsIcEENS_9allocatorIcEEEC2B8nn200100ILi0EEEPKc
	retsp 2
	.cc_bottom _ZNK4padl3sdp16SdpErrorCategory7messageEi.function
.Lfunc_end0:
	.size	_ZNK4padl3sdp16SdpErrorCategory7messageEi, .Lfunc_end0-_ZNK4padl3sdp16SdpErrorCategory7messageEi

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

	.globl	_ZN4padl3sdp18sdp_error_categoryEv
	.p2align	1
	.type	_ZN4padl3sdp18sdp_error_categoryEv,@function
	.cc_top _ZN4padl3sdp18sdp_error_categoryEv.function,_ZN4padl3sdp18sdp_error_categoryEv
	.p2align 2
_ZN4padl3sdp18sdp_error_categoryEv:
	ENTSP_lu6 0
	ldaw r11, cp[_ZZN4padl3sdp18sdp_error_categoryEvE8category]
	mov r0, r11
	retsp 0
	.cc_bottom _ZN4padl3sdp18sdp_error_categoryEv.function
.Lfunc_end2:
	.size	_ZN4padl3sdp18sdp_error_categoryEv, .Lfunc_end2-_ZN4padl3sdp18sdp_error_categoryEv

	.globl	_ZN4padl3sdp15make_error_codeENS0_8SdpErrorE
	.p2align	1
	.type	_ZN4padl3sdp15make_error_codeENS0_8SdpErrorE,@function
	.cc_top _ZN4padl3sdp15make_error_codeENS0_8SdpErrorE.function,_ZN4padl3sdp15make_error_codeENS0_8SdpErrorE
	.p2align 2
_ZN4padl3sdp15make_error_codeENS0_8SdpErrorE:
	ENTSP_lu6 0
	stw r1, r0[0]
	ldaw r11, cp[_ZZN4padl3sdp18sdp_error_categoryEvE8category]
	stw r11, r0[1]
	retsp 0
	.cc_bottom _ZN4padl3sdp15make_error_codeENS0_8SdpErrorE.function
.Lfunc_end3:
	.size	_ZN4padl3sdp15make_error_codeENS0_8SdpErrorE, .Lfunc_end3-_ZN4padl3sdp15make_error_codeENS0_8SdpErrorE

	.weak	_ZN4padl3sdp16SdpErrorCategoryD0Ev
	.p2align	1
	.type	_ZN4padl3sdp16SdpErrorCategoryD0Ev,@function
	.cc_top _ZN4padl3sdp16SdpErrorCategoryD0Ev.function,_ZN4padl3sdp16SdpErrorCategoryD0Ev
	.p2align 2
_ZN4padl3sdp16SdpErrorCategoryD0Ev:
	ENTSP_lu6 2
	stw r4, sp[1]
	mov r4, r0
	bl _ZNSt3__114error_categoryD2Ev
	ldc r1, 4
	mov r0, r4
	bl _ZdlPvj
	ldw r4, sp[1]
	retsp 2
	.cc_bottom _ZN4padl3sdp16SdpErrorCategoryD0Ev.function
.Lfunc_end4:
	.size	_ZN4padl3sdp16SdpErrorCategoryD0Ev, .Lfunc_end4-_ZN4padl3sdp16SdpErrorCategoryD0Ev

	.weak	_ZNK4padl3sdp16SdpErrorCategory4nameEv
	.p2align	1
	.type	_ZNK4padl3sdp16SdpErrorCategory4nameEv,@function
	.cc_top _ZNK4padl3sdp16SdpErrorCategory4nameEv.function,_ZNK4padl3sdp16SdpErrorCategory4nameEv
	.p2align 2
_ZNK4padl3sdp16SdpErrorCategory4nameEv:
	ENTSP_lu6 0
	ldaw r11, cp[.L.str.10]
	mov r0, r11
	retsp 0
	.cc_bottom _ZNK4padl3sdp16SdpErrorCategory4nameEv.function
.Lfunc_end5:
	.size	_ZNK4padl3sdp16SdpErrorCategory4nameEv, .Lfunc_end5-_ZNK4padl3sdp16SdpErrorCategory4nameEv

	.section	.cp.rodata.string,"aMSc",@progbits
	.cc_top .L.str.data,.L.str
	.p2align	2
	.type	.L.str,@object
	.size	.L.str, 15
.L.str:
.asciiz"malformed line"
	.cc_bottom .L.str.data
	.cc_top .L.str.1.data,.L.str.1
	.p2align	2
	.type	.L.str.1,@object
	.size	.L.str.1, 24
.L.str.1:
.asciiz"unsupported SDP version"
	.cc_bottom .L.str.1.data
	.cc_top .L.str.2.data,.L.str.2
	.p2align	2
	.type	.L.str.2,@object
	.size	.L.str.2, 23
.L.str.2:
.asciiz"missing required field"
	.cc_bottom .L.str.2.data
	.cc_top .L.str.3.data,.L.str.3
	.p2align	2
	.type	.L.str.3,@object
	.size	.L.str.3, 36
.L.str.3:
.asciiz"unsupported network or address type"
	.cc_bottom .L.str.3.data
	.cc_top .L.str.4.data,.L.str.4
	.p2align	2
	.type	.L.str.4,@object
	.size	.L.str.4, 21
.L.str.4:
.asciiz"unsupported encoding"
	.cc_bottom .L.str.4.data
	.cc_top .L.str.5.data,.L.str.5
	.p2align	2
	.type	.L.str.5,@object
	.size	.L.str.5, 30
.L.str.5:
.asciiz"too many audio media sections"
	.cc_bottom .L.str.5.data
	.cc_top .L.str.6.data,.L.str.6
	.p2align	2
	.type	.L.str.6,@object
	.size	.L.str.6, 18
.L.str.6:
.asciiz"unknown SDP error"
	.cc_bottom .L.str.6.data
	.section	.cp.rodata,"ac",@progbits
	.cc_top _ZZN4padl3sdp18sdp_error_categoryEvE8category.data,_ZZN4padl3sdp18sdp_error_categoryEvE8category
	.p2align	2
	.type	_ZZN4padl3sdp18sdp_error_categoryEvE8category,@object
	.size	_ZZN4padl3sdp18sdp_error_categoryEvE8category, 4
_ZZN4padl3sdp18sdp_error_categoryEvE8category:
	.long	_ZTVN4padl3sdp16SdpErrorCategoryE+8
	.cc_bottom _ZZN4padl3sdp18sdp_error_categoryEvE8category.data
	.section	.dp.rodata,"awd",@progbits
	.cc_top _ZTVN4padl3sdp16SdpErrorCategoryE.data,_ZTVN4padl3sdp16SdpErrorCategoryE
	.globl	_ZTVN4padl3sdp16SdpErrorCategoryE
	.p2align	2
	.type	_ZTVN4padl3sdp16SdpErrorCategoryE,@object
	.size	_ZTVN4padl3sdp16SdpErrorCategoryE, 36
_ZTVN4padl3sdp16SdpErrorCategoryE:
	.long	0
	.long	0
	.long	_ZNSt3__114error_categoryD2Ev
	.long	_ZN4padl3sdp16SdpErrorCategoryD0Ev
	.long	_ZNK4padl3sdp16SdpErrorCategory4nameEv
	.long	_ZNKSt3__114error_category23default_error_conditionEi
	.long	_ZNKSt3__114error_category10equivalentEiRKNS_15error_conditionE
	.long	_ZNKSt3__114error_category10equivalentERKNS_10error_codeEi
	.long	_ZNK4padl3sdp16SdpErrorCategory7messageEi
	.cc_bottom _ZTVN4padl3sdp16SdpErrorCategoryE.data
	.section	.cp.rodata.string,"aMSc",@progbits
	.cc_top .L.str.10.data,.L.str.10
	.p2align	2
	.type	.L.str.10,@object
	.size	.L.str.10, 9
.L.str.10:
.asciiz"padl.sdp"
	.cc_bottom .L.str.10.data
	.section	.cp.rodata,"ac",@progbits
	.cc_top .Lswitch.table._ZNK4padl3sdp16SdpErrorCategory7messageEi.data,.Lswitch.table._ZNK4padl3sdp16SdpErrorCategory7messageEi
	.p2align	2
	.type	.Lswitch.table._ZNK4padl3sdp16SdpErrorCategory7messageEi,@object
	.size	.Lswitch.table._ZNK4padl3sdp16SdpErrorCategory7messageEi, 24
.Lswitch.table._ZNK4padl3sdp16SdpErrorCategory7messageEi:
	.long	.L.str
	.long	.L.str.1
	.long	.L.str.2
	.long	.L.str.3
	.long	.L.str.4
	.long	.L.str.5
	.cc_bottom .Lswitch.table._ZNK4padl3sdp16SdpErrorCategory7messageEi.data
	.globl	_ZNK4padl3sdp16SdpErrorCategory7messageEi.nstackwords
	.weak	_ZNK4padl3sdp16SdpErrorCategory7messageEi.nstackwords
	.set	_ZNK4padl3sdp16SdpErrorCategory7messageEi.nstackwords,((_ZNSt3__112basic_stringIcNS_11char_traitsIcEENS_9allocatorIcEEEC2B8nn200100ILi0EEEPKc.nstackwords) + 2)
	.globl	_ZNK4padl3sdp16SdpErrorCategory7messageEi.maxcores
	.weak	_ZNK4padl3sdp16SdpErrorCategory7messageEi.maxcores
	.set	_ZNK4padl3sdp16SdpErrorCategory7messageEi.maxcores,_ZNSt3__112basic_stringIcNS_11char_traitsIcEENS_9allocatorIcEEEC2B8nn200100ILi0EEEPKc.maxcores $M 1
	.globl	_ZNK4padl3sdp16SdpErrorCategory7messageEi.maxtimers
	.weak	_ZNK4padl3sdp16SdpErrorCategory7messageEi.maxtimers
	.set	_ZNK4padl3sdp16SdpErrorCategory7messageEi.maxtimers,_ZNSt3__112basic_stringIcNS_11char_traitsIcEENS_9allocatorIcEEEC2B8nn200100ILi0EEEPKc.maxtimers $M 0
	.globl	_ZNK4padl3sdp16SdpErrorCategory7messageEi.maxchanends
	.weak	_ZNK4padl3sdp16SdpErrorCategory7messageEi.maxchanends
	.set	_ZNK4padl3sdp16SdpErrorCategory7messageEi.maxchanends,_ZNSt3__112basic_stringIcNS_11char_traitsIcEENS_9allocatorIcEEEC2B8nn200100ILi0EEEPKc.maxchanends $M 0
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
	.globl	_ZN4padl3sdp18sdp_error_categoryEv.nstackwords
	.weak	_ZN4padl3sdp18sdp_error_categoryEv.nstackwords
	.set	_ZN4padl3sdp18sdp_error_categoryEv.nstackwords,0
	.globl	_ZN4padl3sdp18sdp_error_categoryEv.maxcores
	.weak	_ZN4padl3sdp18sdp_error_categoryEv.maxcores
	.set	_ZN4padl3sdp18sdp_error_categoryEv.maxcores,1
	.globl	_ZN4padl3sdp18sdp_error_categoryEv.maxtimers
	.weak	_ZN4padl3sdp18sdp_error_categoryEv.maxtimers
	.set	_ZN4padl3sdp18sdp_error_categoryEv.maxtimers,0
	.globl	_ZN4padl3sdp18sdp_error_categoryEv.maxchanends
	.weak	_ZN4padl3sdp18sdp_error_categoryEv.maxchanends
	.set	_ZN4padl3sdp18sdp_error_categoryEv.maxchanends,0
	.globl	_ZN4padl3sdp15make_error_codeENS0_8SdpErrorE.nstackwords
	.weak	_ZN4padl3sdp15make_error_codeENS0_8SdpErrorE.nstackwords
	.set	_ZN4padl3sdp15make_error_codeENS0_8SdpErrorE.nstackwords,0
	.globl	_ZN4padl3sdp15make_error_codeENS0_8SdpErrorE.maxcores
	.weak	_ZN4padl3sdp15make_error_codeENS0_8SdpErrorE.maxcores
	.set	_ZN4padl3sdp15make_error_codeENS0_8SdpErrorE.maxcores,1
	.globl	_ZN4padl3sdp15make_error_codeENS0_8SdpErrorE.maxtimers
	.weak	_ZN4padl3sdp15make_error_codeENS0_8SdpErrorE.maxtimers
	.set	_ZN4padl3sdp15make_error_codeENS0_8SdpErrorE.maxtimers,0
	.globl	_ZN4padl3sdp15make_error_codeENS0_8SdpErrorE.maxchanends
	.weak	_ZN4padl3sdp15make_error_codeENS0_8SdpErrorE.maxchanends
	.set	_ZN4padl3sdp15make_error_codeENS0_8SdpErrorE.maxchanends,0
	.globl	_ZN4padl3sdp16SdpErrorCategoryD0Ev.nstackwords
	.weak	_ZN4padl3sdp16SdpErrorCategoryD0Ev.nstackwords
	.set	_ZN4padl3sdp16SdpErrorCategoryD0Ev.nstackwords,((_ZNSt3__114error_categoryD2Ev.nstackwords $M _ZdlPvj.nstackwords) + 2)
	.globl	_ZN4padl3sdp16SdpErrorCategoryD0Ev.maxcores
	.weak	_ZN4padl3sdp16SdpErrorCategoryD0Ev.maxcores
	.set	_ZN4padl3sdp16SdpErrorCategoryD0Ev.maxcores,_ZNSt3__114error_categoryD2Ev.maxcores $M _ZdlPvj.maxcores $M 1
	.globl	_ZN4padl3sdp16SdpErrorCategoryD0Ev.maxtimers
	.weak	_ZN4padl3sdp16SdpErrorCategoryD0Ev.maxtimers
	.set	_ZN4padl3sdp16SdpErrorCategoryD0Ev.maxtimers,_ZNSt3__114error_categoryD2Ev.maxtimers $M _ZdlPvj.maxtimers $M 0
	.globl	_ZN4padl3sdp16SdpErrorCategoryD0Ev.maxchanends
	.weak	_ZN4padl3sdp16SdpErrorCategoryD0Ev.maxchanends
	.set	_ZN4padl3sdp16SdpErrorCategoryD0Ev.maxchanends,_ZNSt3__114error_categoryD2Ev.maxchanends $M _ZdlPvj.maxchanends $M 0
	.globl	_ZNK4padl3sdp16SdpErrorCategory4nameEv.nstackwords
	.weak	_ZNK4padl3sdp16SdpErrorCategory4nameEv.nstackwords
	.set	_ZNK4padl3sdp16SdpErrorCategory4nameEv.nstackwords,0
	.globl	_ZNK4padl3sdp16SdpErrorCategory4nameEv.maxcores
	.weak	_ZNK4padl3sdp16SdpErrorCategory4nameEv.maxcores
	.set	_ZNK4padl3sdp16SdpErrorCategory4nameEv.maxcores,1
	.globl	_ZNK4padl3sdp16SdpErrorCategory4nameEv.maxtimers
	.weak	_ZNK4padl3sdp16SdpErrorCategory4nameEv.maxtimers
	.set	_ZNK4padl3sdp16SdpErrorCategory4nameEv.maxtimers,0
	.globl	_ZNK4padl3sdp16SdpErrorCategory4nameEv.maxchanends
	.weak	_ZNK4padl3sdp16SdpErrorCategory4nameEv.maxchanends
	.set	_ZNK4padl3sdp16SdpErrorCategory4nameEv.maxchanends,0
