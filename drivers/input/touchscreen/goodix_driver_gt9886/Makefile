ccflags-y := $(filter-out -freorder-blocks -fschedule-insns, $(ccflags-y))
ccflags-y += -mllvm -inline-threshold=15000 -funroll-loops -ftree-vectorize -ffast-math -fomit-frame-pointer -fstrict-aliasing 
ccflags-y += -mllvm -inlinehint-threshold=10000 -funroll-loops -ftree-vectorize -ffast-math -fomit-frame-pointer -fstrict-aliasing

ccflags-y += -Wno-unused-variable
ccflags-y += -Wno-declaration-after-statement
ccflags-y += -Wno-unused-function
ccflags-y += -Wno-ignored-optimization-argument
obj-$(CONFIG_TOUCHSCREEN_GOODIX_GTX8)     		+= goodix_ts_i2c.o
obj-$(CONFIG_TOUCHSCREEN_GOODIX_GTX8)           	+= goodix_ts_core.o
obj-$(CONFIG_TOUCHSCREEN_GOODIX_GTX8)           	+= goodix_cfg_bin.o
obj-$(CONFIG_TOUCHSCREEN_GOODIX_GTX8_UPDATE)    	+= goodix_gtx8_update.o
obj-$(CONFIG_TOUCHSCREEN_GOODIX_GTX8_GESTURE)   	+= goodix_ts_gesture.o
obj-$(CONFIG_TOUCHSCREEN_GOODIX_GTX8_TOOLS)     	+= goodix_ts_tools.o
