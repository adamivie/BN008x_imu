/**
 * Dual BNO08x IMU - Native STM32F411 HAL
 * 
 * I2C1: PB6 (SCL), PB7 (SDA) - Base IMU
 * I2C2: PB10 (SCL), PB9 (SDA) - Payload IMU
 * USB CDC for serial output
 */

#include "stm32f4xx_hal.h"
#include "usbd_core.h"
#include "usbd_cdc.h"
#include "usbd_cdc_if.h"
#include "usbd_desc.h"
#include <string.h>
#include <stdio.h>
#include <stdarg.h>

// Handles
I2C_HandleTypeDef hi2c1;
I2C_HandleTypeDef hi2c2;
USBD_HandleTypeDef hUsbDeviceFS;

// BNO08x
#define BNO08X_ADDR_A 0x4A
#define BNO08X_ADDR_B 0x4B
static uint8_t bno_addr = BNO08X_ADDR_B;  // Default, will auto-detect

// Packet protocol
#define HEADER1 0xAA
#define HEADER2 0x55
#define PACKET_SIZE 35

// State
static uint8_t base_addr = 0;      // Detected I2C address for base IMU
static uint8_t payload_addr = 0;   // Detected I2C address for payload IMU
static uint32_t packets_sent = 0;
static uint32_t last_stats = 0;
static uint8_t streaming = 1;      // Start streaming by default

// Quaternions
static float base_quat[4] = {1.0f, 0.0f, 0.0f, 0.0f};
static float payload_quat[4] = {1.0f, 0.0f, 0.0f, 0.0f};

// SHTP buffer
static uint8_t shtp_buf[300];
static uint8_t seq_num[4] = {0};

// Forward declarations
void SystemClock_Config(void);
void MX_GPIO_Init(void);
void MX_I2C1_Init(void);
void MX_I2C2_Init(void);
void MX_USB_DEVICE_Init(void);
void Error_Handler(void);

// USB CDC print
static char print_buf[256];
void cdc_print(const char *str) {
    CDC_Transmit_FS((uint8_t*)str, strlen(str));
    HAL_Delay(2);
}

void cdc_printf(const char *fmt, ...) {
    va_list args;
    va_start(args, fmt);
    vsnprintf(print_buf, sizeof(print_buf), fmt, args);
    va_end(args);
    cdc_print(print_buf);
}

// I2C scan with both BNO addresses
void scan_bus(I2C_HandleTypeDef *hi2c, const char *name) {
    cdc_printf("\r\nScanning %s...\r\n", name);
    int count = 0;
    
    // Try BNO085 addresses first with extra detail
    for (uint8_t addr = 0x4A; addr <= 0x4B; addr++) {
        HAL_StatusTypeDef st = HAL_I2C_IsDeviceReady(hi2c, addr << 1, 3, 100);
        if (st == HAL_OK) {
            cdc_printf("  >> BNO08x at 0x%02X\r\n", addr);
            count++;
        } else {
            cdc_printf("  0x%02X: %s (err=0x%lx)\r\n", addr, 
                      st == HAL_TIMEOUT ? "TIMEOUT" : "NACK",
                      hi2c->ErrorCode);
        }
    }
    
    // Full scan
    for (uint8_t addr = 1; addr < 127; addr++) {
        if (addr == 0x4A || addr == 0x4B) continue;  // Already checked
        if (HAL_I2C_IsDeviceReady(hi2c, addr << 1, 1, 10) == HAL_OK) {
            cdc_printf("  Device at 0x%02X\r\n", addr);
            count++;
        }
    }
    cdc_printf("  Total: %d devices\r\n", count);
}

// SHTP read
int shtp_read(I2C_HandleTypeDef *hi2c, uint8_t addr, uint8_t *buf, int max_len) {
    if (HAL_I2C_Master_Receive(hi2c, addr << 1, buf, 4, 100) != HAL_OK) {
        return -1;
    }
    uint16_t length = (buf[1] << 8) | buf[0];
    length &= 0x7FFF;
    if (length == 0 || length > max_len) return 0;
    if (HAL_I2C_Master_Receive(hi2c, addr << 1, buf, length, 100) != HAL_OK) {
        return -1;
    }
    return length;
}

// SHTP write
int shtp_write(I2C_HandleTypeDef *hi2c, uint8_t addr, uint8_t channel, uint8_t *data, int len) {
    int total = len + 4;
    shtp_buf[0] = total & 0xFF;
    shtp_buf[1] = (total >> 8) & 0x7F;
    shtp_buf[2] = channel;
    shtp_buf[3] = seq_num[channel]++;
    memcpy(&shtp_buf[4], data, len);
    if (HAL_I2C_Master_Transmit(hi2c, addr << 1, shtp_buf, total, 100) != HAL_OK) {
        return -1;
    }
    return len;
}

// BNO08x soft reset
void bno_reset(I2C_HandleTypeDef *hi2c, uint8_t addr) {
    uint8_t cmd[] = {1};
    shtp_write(hi2c, addr, 1, cmd, 1);
}

// Enable rotation vector
int bno_enable_rotation_vector(I2C_HandleTypeDef *hi2c, uint8_t addr, uint32_t interval_us) {
    uint8_t cmd[17] = {0};
    cmd[0] = 0xFD;  // Set Feature Command
    cmd[1] = 0x05;  // Rotation Vector
    cmd[5] = interval_us & 0xFF;
    cmd[6] = (interval_us >> 8) & 0xFF;
    cmd[7] = (interval_us >> 16) & 0xFF;
    cmd[8] = (interval_us >> 24) & 0xFF;
    return shtp_write(hi2c, addr, 2, cmd, 17);
}

// Read rotation vector
int bno_read_rotation_vector(I2C_HandleTypeDef *hi2c, uint8_t addr, float *quat) {
    int len = shtp_read(hi2c, addr, shtp_buf, sizeof(shtp_buf));
    if (len < 14 || shtp_buf[2] != 3) return 0;  // Channel 3 = input reports
    
    // SHTP header is 4 bytes, then reports follow
    // Report format per datasheet section 1.3.5.2:
    // Byte 0: Report ID (0x05 = Rotation Vector)
    // Byte 1: Sequence number
    // Byte 2: Status (bits 1:0 = accuracy)
    // Byte 3: Delay
    // Byte 4-5: i (Q14)
    // Byte 6-7: j (Q14)
    // Byte 8-9: k (Q14)
    // Byte 10-11: Real/w (Q14)
    // Byte 12-13: Accuracy (Q12)
    
    int offset = 4;  // Skip SHTP header
    
    // Scan for rotation vector report
    while (offset < len - 13) {
        uint8_t report_id = shtp_buf[offset];
        if (report_id == 0x05) {  // Rotation Vector
            // Parse Q14 fixed-point quaternion components
            int16_t qi = (int16_t)((shtp_buf[offset+5] << 8) | shtp_buf[offset+4]);
            int16_t qj = (int16_t)((shtp_buf[offset+7] << 8) | shtp_buf[offset+6]);
            int16_t qk = (int16_t)((shtp_buf[offset+9] << 8) | shtp_buf[offset+8]);
            int16_t qr = (int16_t)((shtp_buf[offset+11] << 8) | shtp_buf[offset+10]);
            
            float scale = 1.0f / 16384.0f;  // Q14 format = 2^14
            quat[0] = qr * scale;  // w (real)
            quat[1] = qi * scale;  // x (i)
            quat[2] = qj * scale;  // y (j)
            quat[3] = qk * scale;  // z (k)
            return 1;
        }
        offset++;
    }
    return 0;
}

// Initialize BNO08x - returns detected address or 0 if failed
uint8_t init_bno08x(I2C_HandleTypeDef *hi2c, const char *name) {
    cdc_printf("\r\n=== %s IMU ===\r\n", name);
    
    // Try both addresses
    uint8_t addr = 0;
    for (uint8_t try_addr = 0x4A; try_addr <= 0x4B; try_addr++) {
        if (HAL_I2C_IsDeviceReady(hi2c, try_addr << 1, 3, 100) == HAL_OK) {
            addr = try_addr;
            cdc_printf("  Device detected at 0x%02X\r\n", addr);
            break;
        }
    }
    
    if (addr == 0) {
        cdc_print("  NOT DETECTED at 0x4A or 0x4B!\r\n");
        return 0;
    }
    
    cdc_print("  Resetting...\r\n");
    bno_reset(hi2c, addr);
    HAL_Delay(150);
    
    // Flush
    for (int i = 0; i < 10; i++) {
        shtp_read(hi2c, addr, shtp_buf, sizeof(shtp_buf));
        HAL_Delay(10);
    }
    
    cdc_print("  Enabling rotation vector at 100Hz...\r\n");
    if (bno_enable_rotation_vector(hi2c, addr, 10000) < 0) {
        cdc_print("  Failed!\r\n");
        return 0;
    }
    
    HAL_Delay(50);
    cdc_printf("  Init complete (addr=0x%02X)\r\n", addr);
    return addr;
}

// CRC
uint8_t calc_crc(uint8_t *data, int len) {
    uint8_t crc = 0;
    for (int i = 0; i < len; i++) crc ^= data[i];
    return crc;
}

// Send packet
void send_dual_packet(void) {
    uint8_t packet[PACKET_SIZE];
    packet[0] = HEADER1;
    packet[1] = HEADER2;
    memcpy(&packet[2], base_quat, 16);
    memcpy(&packet[18], payload_quat, 16);
    packet[34] = calc_crc(&packet[2], 32);
    CDC_Transmit_FS(packet, PACKET_SIZE);
    packets_sent++;
}

int main(void) {
    HAL_Init();
    SystemClock_Config();
    MX_GPIO_Init();
    MX_I2C1_Init();
    MX_I2C2_Init();
    MX_USB_DEVICE_Init();
    
    // Boot blink
    for (int i = 0; i < 6; i++) {
        HAL_GPIO_TogglePin(GPIOC, GPIO_PIN_13);
        HAL_Delay(50);
    }
    HAL_GPIO_WritePin(GPIOC, GPIO_PIN_13, GPIO_PIN_SET);
    
    HAL_Delay(2000);  // USB enumeration
    
    cdc_print("\r\n\r\n========================================\r\n");
    cdc_print("Dual BNO08x IMU - Native STM32 HAL\r\n");
    cdc_print("========================================\r\n");
    cdc_printf("Build: %s %s\r\n", __DATE__, __TIME__);
    cdc_print("I2C1: PB6(SCL)/PB7(SDA) - Base IMU\r\n");
    cdc_print("I2C2: PB10(SCL)/PB9(SDA) - Payload IMU\r\n");
    
    // Scan buses
    scan_bus(&hi2c1, "I2C1");
    scan_bus(&hi2c2, "I2C2");
    
    // Initialize IMUs
    base_addr = init_bno08x(&hi2c1, "Base");
    payload_addr = init_bno08x(&hi2c2, "Payload");
    
    cdc_print("\r\n=== Summary ===\r\n");
    cdc_printf("Base IMU (I2C1): %s (0x%02X)\r\n", base_addr ? "OK" : "FAIL", base_addr);
    cdc_printf("Payload IMU (I2C2): %s (0x%02X)\r\n", payload_addr ? "OK" : "FAIL", payload_addr);
    cdc_print("\r\nStarting main loop...\r\n\r\n");
    
    last_stats = HAL_GetTick();
    
    while (1) {
        // Check for USB commands
        extern uint8_t UserRxBufferFS[];
        extern uint32_t rx_count;
        if (rx_count > 0) {
            char cmd = UserRxBufferFS[0];
            rx_count = 0;
            if (cmd == 's' || cmd == 'S') {
                cdc_print("\r\n=== RE-SCAN ===\r\n");
                scan_bus(&hi2c1, "I2C1");
                scan_bus(&hi2c2, "I2C2");
            } else if (cmd == 'r' || cmd == 'R') {
                cdc_print("\r\n=== RE-INIT ===\r\n");
                base_addr = init_bno08x(&hi2c1, "Base");
                payload_addr = init_bno08x(&hi2c2, "Payload");
                cdc_printf("Base: %s (0x%02X), Payload: %s (0x%02X)\r\n", 
                          base_addr ? "OK" : "FAIL", base_addr,
                          payload_addr ? "OK" : "FAIL", payload_addr);
            } else if (cmd == 'i' || cmd == 'I') {
                cdc_print("\r\n=== I2C STATUS ===\r\n");
                cdc_printf("I2C1: State=%lu, Error=0x%lx\r\n", 
                          (uint32_t)hi2c1.State, hi2c1.ErrorCode);
                cdc_printf("I2C2: State=%lu, Error=0x%lx\r\n", 
                          (uint32_t)hi2c2.State, hi2c2.ErrorCode);
            } else if (cmd == 't' || cmd == 'T') {
                // Quick test: try to read from both addresses on both buses
                cdc_print("\r\n=== I2C TEST ===\r\n");
                uint8_t test[4];
                for (uint8_t addr = 0x4A; addr <= 0x4B; addr++) {
                    HAL_StatusTypeDef st = HAL_I2C_Master_Receive(&hi2c1, addr << 1, test, 4, 100);
                    cdc_printf("I2C1 0x%02X: %s (err=0x%lx)\r\n", addr,
                              st == HAL_OK ? "OK" : "FAIL", hi2c1.ErrorCode);
                }
                for (uint8_t addr = 0x4A; addr <= 0x4B; addr++) {
                    HAL_StatusTypeDef st = HAL_I2C_Master_Receive(&hi2c2, addr << 1, test, 4, 100);
                    cdc_printf("I2C2 0x%02X: %s (err=0x%lx)\r\n", addr,
                              st == HAL_OK ? "OK" : "FAIL", hi2c2.ErrorCode);
                }
            } else if (cmd == 'h' || cmd == 'H' || cmd == '?') {
                cdc_print("\r\nCommands: s=scan, r=reinit, i=i2c, t=test, d=debug, p=pause/resume, h=help\r\n");
            } else if (cmd == 'd' || cmd == 'D') {
                // Dump raw SHTP data
                streaming = 0;  // Pause streaming
                cdc_print("\r\n=== SHTP DEBUG ===\r\n");
                if (base_addr) {
                    int len = shtp_read(&hi2c1, base_addr, shtp_buf, sizeof(shtp_buf));
                    cdc_printf("I2C1 addr=0x%02X len=%d ch=%d\r\n", base_addr, len, len > 2 ? shtp_buf[2] : -1);
                    if (len > 0) {
                        cdc_print("Raw: ");
                        for (int i = 0; i < (len < 40 ? len : 40); i++) {
                            cdc_printf("%02X ", shtp_buf[i]);
                        }
                        cdc_print("\r\n");
                    }
                } else {
                    cdc_print("Base IMU not initialized\r\n");
                }
            } else if (cmd == 'p' || cmd == 'P') {
                streaming = !streaming;
                cdc_printf("Streaming: %s\r\n", streaming ? "ON" : "OFF");
            }
        }
        
        if (base_addr) bno_read_rotation_vector(&hi2c1, base_addr, base_quat);
        if (payload_addr) bno_read_rotation_vector(&hi2c2, payload_addr, payload_quat);
        
        if (streaming && (base_addr || payload_addr)) send_dual_packet();
        
        // LED blink
        static uint32_t last_blink = 0;
        uint32_t interval = (base_addr && payload_addr) ? 1000 :
                           (base_addr || payload_addr) ? 500 : 100;
        if (HAL_GetTick() - last_blink >= interval) {
            HAL_GPIO_TogglePin(GPIOC, GPIO_PIN_13);
            last_blink = HAL_GetTick();
        }
        
        // Stats
        if (HAL_GetTick() - last_stats >= 5000) {
            cdc_printf("Base=%s Payload=%s Rate=%luHz\r\n",
                      base_addr ? "OK" : "FAIL",
                      payload_addr ? "OK" : "FAIL",
                      (packets_sent * 1000) / (HAL_GetTick() - last_stats));
            packets_sent = 0;
            last_stats = HAL_GetTick();
        }
    }
}

void SystemClock_Config(void) {
    RCC_OscInitTypeDef RCC_OscInitStruct = {0};
    RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

    __HAL_RCC_PWR_CLK_ENABLE();
    __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE1);

    // HSE 25MHz -> 96MHz system, 48MHz USB
    RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
    RCC_OscInitStruct.HSEState = RCC_HSE_ON;
    RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
    RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
    RCC_OscInitStruct.PLL.PLLM = 25;
    RCC_OscInitStruct.PLL.PLLN = 192;
    RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV2;
    RCC_OscInitStruct.PLL.PLLQ = 4;
    HAL_RCC_OscConfig(&RCC_OscInitStruct);

    RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                                 |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
    RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
    RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
    RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV2;
    RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;
    HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_3);
}

void MX_GPIO_Init(void) {
    GPIO_InitTypeDef GPIO_InitStruct = {0};
    
    __HAL_RCC_GPIOC_CLK_ENABLE();
    __HAL_RCC_GPIOA_CLK_ENABLE();
    __HAL_RCC_GPIOB_CLK_ENABLE();
    
    // LED PC13
    HAL_GPIO_WritePin(GPIOC, GPIO_PIN_13, GPIO_PIN_SET);
    GPIO_InitStruct.Pin = GPIO_PIN_13;
    GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
    GPIO_InitStruct.Pull = GPIO_NOPULL;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(GPIOC, &GPIO_InitStruct);
}

void MX_I2C1_Init(void) {
    GPIO_InitTypeDef GPIO_InitStruct = {0};
    
    __HAL_RCC_I2C1_CLK_ENABLE();
    __HAL_RCC_GPIOB_CLK_ENABLE();
    
    // PB6 = SCL, PB7 = SDA
    GPIO_InitStruct.Pin = GPIO_PIN_6 | GPIO_PIN_7;
    GPIO_InitStruct.Mode = GPIO_MODE_AF_OD;
    GPIO_InitStruct.Pull = GPIO_PULLUP;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
    GPIO_InitStruct.Alternate = GPIO_AF4_I2C1;
    HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);
    
    hi2c1.Instance = I2C1;
    hi2c1.Init.ClockSpeed = 400000;
    hi2c1.Init.DutyCycle = I2C_DUTYCYCLE_2;
    hi2c1.Init.OwnAddress1 = 0;
    hi2c1.Init.AddressingMode = I2C_ADDRESSINGMODE_7BIT;
    hi2c1.Init.DualAddressMode = I2C_DUALADDRESS_DISABLE;
    hi2c1.Init.OwnAddress2 = 0;
    hi2c1.Init.GeneralCallMode = I2C_GENERALCALL_DISABLE;
    hi2c1.Init.NoStretchMode = I2C_NOSTRETCH_DISABLE;
    HAL_I2C_Init(&hi2c1);
}

void MX_I2C2_Init(void) {
    GPIO_InitTypeDef GPIO_InitStruct = {0};
    
    __HAL_RCC_I2C2_CLK_ENABLE();
    __HAL_RCC_GPIOB_CLK_ENABLE();
    
    // PB10 = SCL (AF4 for I2C2)
    GPIO_InitStruct.Pin = GPIO_PIN_10;
    GPIO_InitStruct.Mode = GPIO_MODE_AF_OD;
    GPIO_InitStruct.Pull = GPIO_PULLUP;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
    GPIO_InitStruct.Alternate = GPIO_AF4_I2C2;
    HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);
    
    // PB9 = SDA (AF9 for I2C2 on STM32F411!)
    GPIO_InitStruct.Pin = GPIO_PIN_9;
    GPIO_InitStruct.Alternate = GPIO_AF9_I2C2;
    HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);
    
    hi2c2.Instance = I2C2;
    hi2c2.Init.ClockSpeed = 400000;
    hi2c2.Init.DutyCycle = I2C_DUTYCYCLE_2;
    hi2c2.Init.OwnAddress1 = 0;
    hi2c2.Init.AddressingMode = I2C_ADDRESSINGMODE_7BIT;
    hi2c2.Init.DualAddressMode = I2C_DUALADDRESS_DISABLE;
    hi2c2.Init.OwnAddress2 = 0;
    hi2c2.Init.GeneralCallMode = I2C_GENERALCALL_DISABLE;
    hi2c2.Init.NoStretchMode = I2C_NOSTRETCH_DISABLE;
    HAL_I2C_Init(&hi2c2);
}

void Error_Handler(void) {
    while (1) {
        HAL_GPIO_TogglePin(GPIOC, GPIO_PIN_13);
        HAL_Delay(100);
    }
}

void SysTick_Handler(void) {
    HAL_IncTick();
}

void NMI_Handler(void) {}
void HardFault_Handler(void) { while (1); }
void MemManage_Handler(void) { while (1); }
void BusFault_Handler(void) { while (1); }
void UsageFault_Handler(void) { while (1); }
void SVC_Handler(void) {}
void DebugMon_Handler(void) {}
void PendSV_Handler(void) {}
