# which has the same processor and flash as the XR-AUDIO-216-MC, that the tools do not know
TARGET = XCORE-200-EXPLORER
APP_NAME =

XCC_FLAGS = -O2 -g -report -fxscope -DRGMII=1 -DETHERNET_SUPPORT_HP_QUEUES=1 -DNUM_AES67_RECEIVERS=1 -DNUM_AES67_SENDERS=1
XCC_FLAGS_main.xc = $(XCC_FLAGS) -O3 -falways-inline

# for example, xmake SUBSCRIBE_TO="Stage left"
ifdef SUBSCRIBE_TO
XCC_FLAGS += '-DEXAMPLE_SUBSCRIBE_TO="$(SUBSCRIBE_TO)"'
endif
ifdef SAMPLE_RATE
XCC_FLAGS += -DEXAMPLE_SAMPLE_RATE=$(SAMPLE_RATE)
endif

USED_MODULES = module_audio_216_mc lib_aes67(>=0.1.0) lib_i2s(>=6.0.0)

XMOS_MAKE_PATH ?= ../..
include $(XMOS_MAKE_PATH)/xcommon/module_xcommon/build/Makefile.common
