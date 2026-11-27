/*
 * Copyright (c) 2023, Texas Instruments Incorporated - http://www.ti.com
 * All rights reserved.
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions
 * are met:
 *
 * *  Redistributions of source code must retain the above copyright
 *    notice, this list of conditions and the following disclaimer.
 *
 * *  Redistributions in binary form must reproduce the above copyright
 *    notice, this list of conditions and the following disclaimer in the
 *    documentation and/or other materials provided with the distribution.
 *
 * *  Neither the name of Texas Instruments Incorporated nor the names of
 *    its contributors may be used to endorse or promote products derived
 *    from this software without specific prior written permission.
 *
 * THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
 * AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO,
 * THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR
 * PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT OWNER OR
 * CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL,
 * EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO,
 * PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS;
 * OR BUSINESS INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY,
 * WHETHER IN CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR
 * OTHERWISE) ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE,
 * EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
 */

/*
 *  ============ ti_msp_dl_config.h =============
 *  Configured MSPM0 DriverLib module declarations
 *
 *  DO NOT EDIT - This file is generated for the MSPM0G350X
 *  by the SysConfig tool.
 */
#ifndef ti_msp_dl_config_h
#define ti_msp_dl_config_h

#define CONFIG_MSPM0G350X
#define CONFIG_MSPM0G3507

#if defined(__ti_version__) || defined(__TI_COMPILER_VERSION__)
#define SYSCONFIG_WEAK __attribute__((weak))
#elif defined(__IAR_SYSTEMS_ICC__)
#define SYSCONFIG_WEAK __weak
#elif defined(__GNUC__)
#define SYSCONFIG_WEAK __attribute__((weak))
#endif

#include <ti/devices/msp/msp.h>
#include <ti/driverlib/driverlib.h>
#include <ti/driverlib/m0p/dl_core.h>

#ifdef __cplusplus
extern "C" {
#endif

/*
 *  ======== SYSCFG_DL_init ========
 *  Perform all required MSP DL initialization
 *
 *  This function should be called once at a point before any use of
 *  MSP DL.
 */


/* clang-format off */

#define POWER_STARTUP_DELAY                                                (16)


#define CPUCLK_FREQ                                                     32000000



/* Defines for PWM_R */
#define PWM_R_INST                                                         TIMA1
#define PWM_R_INST_IRQHandler                                   TIMA1_IRQHandler
#define PWM_R_INST_INT_IRQN                                     (TIMA1_INT_IRQn)
#define PWM_R_INST_CLK_FREQ                                             32000000
/* GPIO defines for channel 0 */
#define GPIO_PWM_R_C0_PORT                                                 GPIOA
#define GPIO_PWM_R_C0_PIN                                         DL_GPIO_PIN_10
#define GPIO_PWM_R_C0_IOMUX                                      (IOMUX_PINCM21)
#define GPIO_PWM_R_C0_IOMUX_FUNC                     IOMUX_PINCM21_PF_TIMA1_CCP0
#define GPIO_PWM_R_C0_IDX                                    DL_TIMER_CC_0_INDEX
/* GPIO defines for channel 1 */
#define GPIO_PWM_R_C1_PORT                                                 GPIOA
#define GPIO_PWM_R_C1_PIN                                         DL_GPIO_PIN_11
#define GPIO_PWM_R_C1_IOMUX                                      (IOMUX_PINCM22)
#define GPIO_PWM_R_C1_IOMUX_FUNC                     IOMUX_PINCM22_PF_TIMA1_CCP1
#define GPIO_PWM_R_C1_IDX                                    DL_TIMER_CC_1_INDEX

/* Defines for PWM_L */
#define PWM_L_INST                                                         TIMA0
#define PWM_L_INST_IRQHandler                                   TIMA0_IRQHandler
#define PWM_L_INST_INT_IRQN                                     (TIMA0_INT_IRQn)
#define PWM_L_INST_CLK_FREQ                                             32000000
/* GPIO defines for channel 0 */
#define GPIO_PWM_L_C0_PORT                                                 GPIOA
#define GPIO_PWM_L_C0_PIN                                          DL_GPIO_PIN_0
#define GPIO_PWM_L_C0_IOMUX                                       (IOMUX_PINCM1)
#define GPIO_PWM_L_C0_IOMUX_FUNC                      IOMUX_PINCM1_PF_TIMA0_CCP0
#define GPIO_PWM_L_C0_IDX                                    DL_TIMER_CC_0_INDEX
/* GPIO defines for channel 1 */
#define GPIO_PWM_L_C1_PORT                                                 GPIOA
#define GPIO_PWM_L_C1_PIN                                          DL_GPIO_PIN_1
#define GPIO_PWM_L_C1_IOMUX                                       (IOMUX_PINCM2)
#define GPIO_PWM_L_C1_IOMUX_FUNC                      IOMUX_PINCM2_PF_TIMA0_CCP1
#define GPIO_PWM_L_C1_IDX                                    DL_TIMER_CC_1_INDEX




/* Port definition for Pin Group GPIO_LED */
#define GPIO_LED_PORT                                                    (GPIOB)

/* Defines for PIN_0: GPIOB.13 with pinCMx 30 on package pin 1 */
#define GPIO_LED_PIN_0_PIN                                      (DL_GPIO_PIN_13)
#define GPIO_LED_PIN_0_IOMUX                                     (IOMUX_PINCM30)
/* Port definition for Pin Group GPIO_GRP_0 */
#define GPIO_GRP_0_PORT                                                  (GPIOB)

/* Defines for PIN_1: GPIOB.14 with pinCMx 31 on package pin 2 */
#define GPIO_GRP_0_PIN_1_PIN                                    (DL_GPIO_PIN_14)
#define GPIO_GRP_0_PIN_1_IOMUX                                   (IOMUX_PINCM31)
/* Defines for PIN_DIR_R_1: GPIOA.27 with pinCMx 60 on package pin 31 */
#define GPIO_MOTOR_PIN_DIR_R_1_PORT                                      (GPIOA)
#define GPIO_MOTOR_PIN_DIR_R_1_PIN                              (DL_GPIO_PIN_27)
#define GPIO_MOTOR_PIN_DIR_R_1_IOMUX                             (IOMUX_PINCM60)
/* Defines for PIN_DIR_R_2: GPIOA.28 with pinCMx 3 on package pin 35 */
#define GPIO_MOTOR_PIN_DIR_R_2_PORT                                      (GPIOA)
#define GPIO_MOTOR_PIN_DIR_R_2_PIN                              (DL_GPIO_PIN_28)
#define GPIO_MOTOR_PIN_DIR_R_2_IOMUX                              (IOMUX_PINCM3)
/* Defines for PIN_DIR_L_1: GPIOB.11 with pinCMx 28 on package pin 63 */
#define GPIO_MOTOR_PIN_DIR_L_1_PORT                                      (GPIOB)
#define GPIO_MOTOR_PIN_DIR_L_1_PIN                              (DL_GPIO_PIN_11)
#define GPIO_MOTOR_PIN_DIR_L_1_IOMUX                             (IOMUX_PINCM28)
/* Defines for PIN_DIR_L_2: GPIOB.12 with pinCMx 29 on package pin 64 */
#define GPIO_MOTOR_PIN_DIR_L_2_PORT                                      (GPIOB)
#define GPIO_MOTOR_PIN_DIR_L_2_PIN                              (DL_GPIO_PIN_12)
#define GPIO_MOTOR_PIN_DIR_L_2_IOMUX                             (IOMUX_PINCM29)


/* clang-format on */

void SYSCFG_DL_init(void);
void SYSCFG_DL_initPower(void);
void SYSCFG_DL_GPIO_init(void);
void SYSCFG_DL_SYSCTL_init(void);
void SYSCFG_DL_PWM_R_init(void);
void SYSCFG_DL_PWM_L_init(void);


bool SYSCFG_DL_saveConfiguration(void);
bool SYSCFG_DL_restoreConfiguration(void);

#ifdef __cplusplus
}
#endif

#endif /* ti_msp_dl_config_h */
