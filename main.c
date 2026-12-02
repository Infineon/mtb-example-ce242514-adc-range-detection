/*******************************************************************************
* File Name: main.c
*
* Description: This is the source code for the ADC Pulse Detection Example for
* ModusToolbox.
*
* Related Document: See README.md
*
*
********************************************************************************
* (c) 2026, Infineon Technologies AG, or an affiliate of Infineon
* Technologies AG. All rights reserved.
* This software, associated documentation and materials ("Software") is
* owned by Infineon Technologies AG or one of its affiliates ("Infineon")
* and is protected by and subject to worldwide patent protection, worldwide
* copyright laws, and international treaty provisions. Therefore, you may use
* this Software only as provided in the license agreement accompanying the
* software package from which you obtained this Software. If no license
* agreement applies, then any use, reproduction, modification, translation, or
* compilation of this Software is prohibited without the express written
* permission of Infineon.
*
* Disclaimer: UNLESS OTHERWISE EXPRESSLY AGREED WITH INFINEON, THIS SOFTWARE
* IS PROVIDED AS-IS, WITH NO WARRANTY OF ANY KIND, EXPRESS OR IMPLIED,
* INCLUDING, BUT NOT LIMITED TO, ALL WARRANTIES OF NON-INFRINGEMENT OF
* THIRD-PARTY RIGHTS AND IMPLIED WARRANTIES SUCH AS WARRANTIES OF FITNESS FOR A
* SPECIFIC USE/PURPOSE OR MERCHANTABILITY.
* Infineon reserves the right to make changes to the Software without notice.
* You are responsible for properly designing, programming, and testing the
* functionality and safety of your intended application of the Software, as
* well as complying with any legal requirements related to its use. Infineon
* does not guarantee that the Software will be free from intrusion, data theft
* or loss, or other breaches ("Security Breaches"), and Infineon shall have
* no liability arising out of any Security Breaches. Unless otherwise
* explicitly approved by Infineon, the Software may not be used in any
* application where a failure of the Product or any consequences of the use
* thereof can reasonably be expected to result in personal injury.
********************************************************************************/

/*******************************************************************************
* Header Files
*******************************************************************************/
#include "cybsp.h"
#include "cy_retarget_io.h"
#include "mtb_hal.h"

/*******************************************************************************
* Macros
*******************************************************************************/
/* ADC interrupt priority */
#define IRQ_PRIORITY            2

/* ADC voltage levels */
#define ADC_4_5V_LEVEL          ((uint16_t) (4095 * 4.5 / 5))
#define ADC_3_5V_LEVEL          ((uint16_t) (4095 * 3.5 / 5))
#define ADC_2_5V_LEVEL          ((uint16_t) (4095 * 2.5 / 5))
#define ADC_1_5V_LEVEL          ((uint16_t) (4095 * 1.5 / 5))
#define ADC_0_5V_LEVEL          ((uint16_t) (4095 * 0.5 / 5))

/*******************************************************************************
* Global Variables
*******************************************************************************/
/* Flag set when the ADC output voltage is out of range */
bool g_rangeDetected = false;

/* For the Retarget -IO (Debug UART) usage */
static cy_stc_scb_uart_context_t    UART_context;           /** UART context */
static mtb_hal_uart_t               UART_hal_obj;           /** Debug UART HAL object  */

/*******************************************************************************
* Function Definitions
*******************************************************************************/
/*******************************************************************************
* Function Name: handleAdcIrq
* Summary:
*  ADC Interrupt Handler
* Parameters:
*  none
* Return:
*  none
*******************************************************************************/

void handleAdcIrq(void)
{
    /* Get interrupt source */
    uint32_t irqStatus = Cy_SAR2_Channel_GetInterruptStatusMasked(SARADC_HW, SARADC_RangeDetectionChannel_IDX);

    if (irqStatus == CY_SAR2_INT_CH_RANGE)
    {
        /* Set a flag to inform the main loop of the event */
        g_rangeDetected = true;

        /* Clear interrupt source */
        Cy_SAR2_Channel_ClearInterrupt(SARADC_HW, SARADC_RangeDetectionChannel_IDX, CY_SAR2_INT_CH_RANGE);
    }
    else
    {
        /* Unexpected interrupt */
        CY_ASSERT(false);
    }
}

/*******************************************************************************
* Function Name: configureAdcRangeDetectionMode
* Summary:
*  Function to configure ADC range detection parameters, initialize SAR ADC module, enable interrupt and start
*  conversion.
* Parameters:
*  detectionMode - range detection mode selection
*  upperThreshold - value for upper threshold
*  lowerThreshold - value for lower threshold
* Return:
*  none
*******************************************************************************/

static void configureAdcRangeDetectionMode(cy_en_sar2_range_detection_mode_t detectionMode,
                                            uint16_t upperThreshold, uint16_t lowerThreshold)
{
    /* SAR block is disabled for setting up new range detection parameters */
    Cy_SAR2_Disable(SARADC_HW);
    
    SARADC_RangeDetectionChannel_config.rangeDetectionMode = detectionMode;
    SARADC_RangeDetectionChannel_config.rangeDetectionHiThreshold = upperThreshold;
    SARADC_RangeDetectionChannel_config.rangeDetectionLoThreshold = lowerThreshold;
    
    /* Initialize the SAR module */
    Cy_SAR2_Init(SARADC_HW, &SARADC_config);
    
    /* (Re-)Enable SAR block */
    Cy_SAR2_Enable(SARADC_HW);

    /* Set up the interrupt processing for ADC */
    cy_stc_sysint_t irqCfg =
    {
        .intrSrc = (cy_sysint_int_src_t)((NvicMux3_IRQn << CY_SYSINT_INTRSRC_MUXIRQ_SHIFT) | SARADC_RangeDetectionChannel_IRQ),
        .intrPriority = IRQ_PRIORITY,
    };
    if (Cy_SysInt_Init(&irqCfg, &handleAdcIrq) != CY_SYSINT_SUCCESS)
    {
        CY_ASSERT(0);
    }
    NVIC_EnableIRQ((IRQn_Type) NvicMux3_IRQn);    

    Cy_SAR2_Channel_SetInterruptMask(SARADC_HW, SARADC_RangeDetectionChannel_IDX, CY_SAR2_INT_CH_RANGE);
    
    /* Start first ADC conversion, the ADC will then be re-triggered by hardware in continuous mode */
    Cy_SAR2_Channel_SoftwareTrigger(SARADC_HW, SARADC_RangeDetectionChannel_IDX);
}

/*******************************************************************************
* Function Name: main
* Summary:
*  This is the main function. It initializes the BSP and the retarget-io library. 
*  Later, it shows a menu and prompts the user to select a test case to run.
* Parameters:
*  none
* Return:
*  int
*******************************************************************************/
int main(void)
{   
    cy_rslt_t result;

    /* Variable to store the received character through terminal */ 
    uint8_t uartReadValue;   
    
    /* Initialize the device and board peripherals */
    if (cybsp_init() != CY_RSLT_SUCCESS)
    {
        CY_ASSERT(0);
    }

    /* Debug UART init */
    result = (cy_rslt_t)Cy_SCB_UART_Init(UART_HW, &UART_config, &UART_context);

    /* UART init failed. Stop program execution */
    if (result != CY_RSLT_SUCCESS)
    {
        CY_ASSERT(0);
    }

    Cy_SCB_UART_Enable(UART_HW);

    /* Setup the HAL UART */
    result = mtb_hal_uart_setup(&UART_hal_obj, &UART_hal_config, &UART_context, NULL);

    /* HAL UART init failed. Stop program execution */
    if (result != CY_RSLT_SUCCESS)
    {
        CY_ASSERT(0);
    }

    result = cy_retarget_io_init(&UART_hal_obj);

    /* HAL retarget_io init failed. Stop program execution */
    if (result != CY_RSLT_SUCCESS)
    {
        CY_ASSERT(0);
    }
    
    /* Initialize the SAR module */
    uint16_t upperThreshold = ADC_3_5V_LEVEL;
    uint16_t lowerThreshold = ADC_1_5V_LEVEL;
    cy_en_sar2_range_detection_mode_t rangeDetectionMode = CY_SAR2_RANGE_DETECTION_MODE_OUTSIDE_RANGE;
    configureAdcRangeDetectionMode(rangeDetectionMode, upperThreshold, lowerThreshold);
    
    /* Enable global interrupts */
    __enable_irq();
    
    /* \x1b[2J\x1b[;H - ANSI ESC sequence for clear screen */
    printf("\x1b[2J\x1b[;H");

    printf("***********************************************************\r\n");
    printf("SAR ADC Range Detection\r\n");
    printf("***********************************************************\r\n");
    printf(">> Select one of the options as listed below\r\n");
    printf(">> 0 : Upper Range Threshold : 4.5V / Lower Range Threshold : 3.5V\r\n");
    printf(">> 1 : Upper Range Threshold : 4.5V / Lower Range Threshold : 2.5V\r\n");
    printf(">> 2 : Upper Range Threshold : 4.5V / Lower Range Threshold : 1.5V\r\n");
    printf(">> 3 : Upper Range Threshold : 4.5V / Lower Range Threshold : 0.5V\r\n");
    printf(">> 4 : Upper Range Threshold : 3.5V / Lower Range Threshold : 1.5V\r\n");
    printf(">> 5 : Upper Range Threshold : 2.5V / Lower Range Threshold : 0.5V\r\n");
    printf(">> a : Above Upper Threshold Detection\r\n");
    printf(">> b : Below Lower Threshold Detection\r\n");
    printf(">> i : Inside Range Detection\r\n");
    printf(">> o : Outside Range Detection\r\n\r\n");

    for (;;)
    {
        /* Set user led port pin to high when range condition was detected in the ADC interrupt handler */
        if (g_rangeDetected)
        {
            g_rangeDetected = false;
            Cy_GPIO_Set(CYBSP_USER_LED_PORT, CYBSP_USER_LED_PIN);
            Cy_SysLib_Delay(200);
        }
        /* Set user led port pin to low when no range condition was detected */
        else
        {
            Cy_GPIO_Clr(CYBSP_USER_LED_PORT, CYBSP_USER_LED_PIN);
        }
        
        /* Check if key was pressed and change range detection parameter accordingly */
        uartReadValue = Cy_SCB_UART_Get(UART_HW);
        
        if(uartReadValue != 0xff)
        {
            switch (uartReadValue)
            {
                /* Change upper and lower threshold of range detection */
                case '0':
                    printf("Upper Threshold Set to 4.5V - Lower Threshold Set to 3.5V\r\n");
                    upperThreshold = ADC_4_5V_LEVEL;
                    lowerThreshold = ADC_3_5V_LEVEL;
                    configureAdcRangeDetectionMode(rangeDetectionMode, upperThreshold, lowerThreshold);
                    break;

                case '1':
                    printf("Upper Threshold Set to 4.5V - Lower Threshold Set to 2.5V\r\n");
                    upperThreshold = ADC_4_5V_LEVEL;
                    lowerThreshold = ADC_2_5V_LEVEL;
                    configureAdcRangeDetectionMode(rangeDetectionMode, upperThreshold, lowerThreshold);
                    break;

                case '2':
                    printf("Upper Threshold Set to 4.5V - Lower Threshold Set to 1.5V\r\n");
                    upperThreshold = ADC_4_5V_LEVEL;
                    lowerThreshold = ADC_1_5V_LEVEL;
                    configureAdcRangeDetectionMode(rangeDetectionMode, upperThreshold, lowerThreshold);
                    break;

                case '3':
                    printf("Upper Threshold Set to 4.5V - Lower Threshold Set to 0.5V\r\n");
                    upperThreshold = ADC_4_5V_LEVEL;
                    lowerThreshold = ADC_0_5V_LEVEL;
                    configureAdcRangeDetectionMode(rangeDetectionMode, upperThreshold, lowerThreshold);
                    break;

                case '4':
                    printf("Upper Threshold Set to 3.5V - Lower Threshold Set to 1.5V\r\n");
                    upperThreshold = ADC_3_5V_LEVEL;
                    lowerThreshold = ADC_1_5V_LEVEL;
                    configureAdcRangeDetectionMode(rangeDetectionMode, upperThreshold, lowerThreshold);
                    break;

                case '5':
                    printf("Upper Threshold Set to 2.5V - Lower Threshold Set to 0.5V\r\n");
                    upperThreshold = ADC_2_5V_LEVEL;
                    lowerThreshold = ADC_0_5V_LEVEL;
                    configureAdcRangeDetectionMode(rangeDetectionMode, upperThreshold, lowerThreshold);
                    break;

                /* Change range detection mode */
                case 'a':
                    printf("Above Upper Threshold Detection activated\r\n");
                    rangeDetectionMode = CY_SAR2_RANGE_DETECTION_MODE_ABOVE_HI;
                    configureAdcRangeDetectionMode(rangeDetectionMode, upperThreshold, lowerThreshold);
                    break;
                
                case 'b':
                    printf("Below Lower Threshold Detection activated\r\n");
                    rangeDetectionMode = CY_SAR2_RANGE_DETECTION_MODE_BELOW_LO;
                    configureAdcRangeDetectionMode(rangeDetectionMode, upperThreshold, lowerThreshold);
                    break;
                
                case 'i':
                    printf("Inside Range Detection activated\r\n");
                    rangeDetectionMode = CY_SAR2_RANGE_DETECTION_MODE_INSIDE_RANGE;
                    configureAdcRangeDetectionMode(rangeDetectionMode, upperThreshold, lowerThreshold);
                    break;
                
                case 'o':
                    printf("Outside Range Detection activated\r\n");
                    rangeDetectionMode = CY_SAR2_RANGE_DETECTION_MODE_OUTSIDE_RANGE;
                    configureAdcRangeDetectionMode(rangeDetectionMode, upperThreshold, lowerThreshold);
                    break;
                
                default:
                    break;                    
            }
        }        
    }
}

/* [] END OF FILE */
