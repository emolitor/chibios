/*
    ChibiOS - Copyright (C) 2006-2026 Giovanni Di Sirio.

    Licensed under the Apache License, Version 2.0 (the "License");
    you may not use this file except in compliance with the License.
    You may obtain a copy of the License at

        http://www.apache.org/licenses/LICENSE-2.0

    Unless required by applicable law or agreed to in writing, software
    distributed under the License is distributed on an "AS IS" BASIS,
    WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
    See the License for the specific language governing permissions and
    limitations under the License.
*/

/**
 * @file    CH32X035/ch32_registry.h
 * @brief   CH32X035 capabilities registry.
 *
 * @addtogroup HAL
 * @{
 */

#ifndef CH32_REGISTRY_H
#define CH32_REGISTRY_H

/*===========================================================================*/
/* Platform capabilities.                                                    */
/*===========================================================================*/

/**
 * @name    CH32X035 capabilities
 * @{
 */
/* GPIO attributes. Ports of 24 pads, the number of pads bonded out
   depends on the package.*/
#define CH32_HAS_GPIOA                      TRUE
#define CH32_HAS_GPIOB                      TRUE
#define CH32_HAS_GPIOC                      TRUE

/* USART attributes. All the peripherals are clocked by the HB clock.*/
#define CH32_HAS_USART1                     TRUE
#define CH32_USART1_CLOCK                   CH32_HCLK
#define CH32_HAS_USART2                     TRUE
#define CH32_USART2_CLOCK                   CH32_HCLK
#define CH32_HAS_USART3                     TRUE
#define CH32_USART3_CLOCK                   CH32_HCLK
#define CH32_HAS_USART4                     TRUE
#define CH32_USART4_CLOCK                   CH32_HCLK
#define CH32_HAS_USART5                     FALSE
#define CH32_HAS_USART6                     FALSE
#define CH32_HAS_USART7                     FALSE
#define CH32_HAS_USART8                     FALSE

/* EFL attributes. Every package has 62kB, programmed in 256 bytes pages
   and erased in 1kB sectors (reference manual sections 20.1 and 20.4.3).
   The HSI, which the controller needs, is the system clock and is always
   on (reference manual section 3.3.2).*/
#define CH32_HAS_EFL                        TRUE
#define CH32_FLASH_MEMORY_BASE              0x08000000U
#define CH32_FLASH_SIZE                     (62U * 1024U)
#define CH32_FLASH_PAGE_SIZE                256U
#define CH32_FLASH_SECTOR_SIZE              1024U
#define CH32_HSI_IS_SYSCLK                  TRUE

/* USB attributes. The full speed controller, device mode, on PC16 (D-)
   and PC17 (D+), reference manual chapter 18.*/
#define CH32_HAS_USBFS                      TRUE
/** @} */

#endif /* CH32_REGISTRY_H */

/** @} */
