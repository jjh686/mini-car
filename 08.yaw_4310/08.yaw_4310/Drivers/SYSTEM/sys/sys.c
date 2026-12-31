#include "sys.h"

void stm32_clock_init(uint32_t plln)
{
    HAL_StatusTypeDef ret = HAL_ERROR;
    RCC_OscInitTypeDef rcc_osc_init = {0};
    RCC_ClkInitTypeDef rcc_clk_init = {0};

    rcc_osc_init.OscillatorType = RCC_OSCILLATORTYPE_HSE;
    rcc_osc_init.HSEState = RCC_HSE_ON;
    rcc_osc_init.HSEPredivValue = RCC_HSE_PREDIV_DIV1;
    rcc_osc_init.PLL.PLLState = RCC_PLL_ON;
    rcc_osc_init.PLL.PLLSource = RCC_PLLSOURCE_HSE;
    rcc_osc_init.PLL.PLLMUL = plln;
    ret = HAL_RCC_OscConfig(&rcc_osc_init);
    
    if (ret != HAL_OK)
    {
        /* HSE 起振失败 -> 回退到内部 HSI：HSI/2 * 16 = 64MHz */
        rcc_osc_init.OscillatorType = RCC_OSCILLATORTYPE_HSI;
        rcc_osc_init.HSIState = RCC_HSI_ON;
        rcc_osc_init.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
        rcc_osc_init.PLL.PLLState = RCC_PLL_ON;
        rcc_osc_init.PLL.PLLSource = RCC_PLLSOURCE_HSI_DIV2;
        rcc_osc_init.PLL.PLLMUL = RCC_PLL_MUL16;
        ret = HAL_RCC_OscConfig(&rcc_osc_init);
        if (ret != HAL_OK)
        {
            while(1);   /* HSI 也起不来才死循环 */
        }
    }
    
    rcc_clk_init.ClockType = (RCC_CLOCKTYPE_SYSCLK | RCC_CLOCKTYPE_HCLK | RCC_CLOCKTYPE_PCLK1 | RCC_CLOCKTYPE_PCLK2);
    rcc_clk_init.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
    rcc_clk_init.AHBCLKDivider = RCC_SYSCLK_DIV1;
    rcc_clk_init.APB1CLKDivider = RCC_HCLK_DIV2;
    rcc_clk_init.APB2CLKDivider = RCC_HCLK_DIV1;
    ret = HAL_RCC_ClockConfig(&rcc_clk_init, FLASH_LATENCY_2);
    if (ret != HAL_OK)
    {
        while(1);
    }
}

