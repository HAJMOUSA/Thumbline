################################################################################
# Automatically-generated file. Do not edit!
################################################################################

SHELL = cmd.exe

# Add inputs and outputs from these tool invocations to the build variables 
SYSCFG_SRCS += \
../main.syscfg 

C_SRCS += \
../fft_processor.c \
../logging.c \
../main.c \
./ti_msp_dl_config.c \
C:/ti/mspm0_sdk_2_08_00_03/source/ti/devices/msp/m0p/startup_system_files/ticlang/startup_mspm0g310x_ticlang.c \
../signal_analyzer.c 

GEN_CMDS += \
./device_linker.cmd 

GEN_FILES += \
./device_linker.cmd \
./device.opt \
./ti_msp_dl_config.c 

C_DEPS += \
./fft_processor.d \
./logging.d \
./main.d \
./ti_msp_dl_config.d \
./startup_mspm0g310x_ticlang.d \
./signal_analyzer.d 

GEN_OPTS += \
./device.opt 

OBJS += \
./fft_processor.o \
./logging.o \
./main.o \
./ti_msp_dl_config.o \
./startup_mspm0g310x_ticlang.o \
./signal_analyzer.o 

GEN_MISC_FILES += \
./device.cmd.genlibs \
./ti_msp_dl_config.h \
./Event.dot 

OBJS__QUOTED += \
"fft_processor.o" \
"logging.o" \
"main.o" \
"ti_msp_dl_config.o" \
"startup_mspm0g310x_ticlang.o" \
"signal_analyzer.o" 

GEN_MISC_FILES__QUOTED += \
"device.cmd.genlibs" \
"ti_msp_dl_config.h" \
"Event.dot" 

C_DEPS__QUOTED += \
"fft_processor.d" \
"logging.d" \
"main.d" \
"ti_msp_dl_config.d" \
"startup_mspm0g310x_ticlang.d" \
"signal_analyzer.d" 

GEN_FILES__QUOTED += \
"device_linker.cmd" \
"device.opt" \
"ti_msp_dl_config.c" 

C_SRCS__QUOTED += \
"../fft_processor.c" \
"./ti_msp_dl_config.c" \
"C:/ti/mspm0_sdk_2_08_00_03/source/ti/devices/msp/m0p/startup_system_files/ticlang/startup_mspm0g310x_ticlang.c" \
"../signal_analyzer.c" 

SYSCFG_SRCS__QUOTED += \
"../main.syscfg" 


