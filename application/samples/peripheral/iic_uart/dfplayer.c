#include "dfplayer.h"
#include "pinctrl.h"
#include "uart.h"
#include "soc_osal.h"
#include "errcode.h"
#include "osal_debug.h"

// ==================== 硬件配置（已迁移到UART2） ====================
#define DFP_UART_BUS    2       // 硬件UART2总线
#define DFP_TX_PIN      8       // GPIO8 → UART2_TXD
#define DFP_RX_PIN      7       // GPIO7 → UART2_RXD
#define DFP_PIN_MODE    PIN_MODE_1  // 复用模式1 = UART2功能
#define DFP_BAUDRATE    9600    // DFPlayer默认波特率
#define DFP_RX_BUF_SIZE 16
// =====================================================================

#define DFP_START    0x7E
#define DFP_VERSION  0xFF
#define DFP_LEN      0x06
#define DFP_FB_OFF   0x00
#define DFP_END      0xEF

#define DFP_CMD_RESET    0x0C
#define DFP_CMD_PLAY_ID  0x03
#define DFP_CMD_SET_VOL  0x06
#define DFP_CMD_STOP     0x0E

static uint8_t g_dfp_rx_buf[DFP_RX_BUF_SIZE];

static uint16_t dfp_calc_check(uint8_t *buf, uint8_t len)
{
    uint16_t sum = 0;
    for(uint8_t i = 0; i < len; i++){
        sum += buf[i];
    }
    return (0xFFFF - sum) + 1;
}

static int32_t dfp_send_cmd(uint8_t cmd, uint16_t param)
{
    uint8_t cmd_buf[10] = {0};
    uint8_t idx = 0;
    uint16_t chk;

    cmd_buf[idx++] = DFP_START;
    cmd_buf[idx++] = DFP_VERSION;
    cmd_buf[idx++] = DFP_LEN;
    cmd_buf[idx++] = cmd;
    cmd_buf[idx++] = DFP_FB_OFF;
    cmd_buf[idx++] = (param >> 8) & 0xFF;
    cmd_buf[idx++] = param & 0xFF;

    chk = dfp_calc_check(&cmd_buf[1], 6);
    cmd_buf[idx++] = (chk >> 8) & 0xFF;
    cmd_buf[idx++] = chk & 0xFF;
    cmd_buf[idx++] = DFP_END;

    int32_t ret = uapi_uart_write(DFP_UART_BUS, cmd_buf, idx, 0);
    osal_printk("[DFP DEBUG] cmd 0x%02x param%d len%d\r\n", cmd, param, ret);
    osal_msleep(20);
    return ret;
}

uint32_t dfplayer_init(void)
{
    uint32_t ret;

    // 配置引脚为UART2功能
    uapi_pin_set_mode(DFP_TX_PIN, DFP_PIN_MODE);
    uapi_pin_set_mode(DFP_RX_PIN, DFP_PIN_MODE);

    uart_attr_t attr = {
        .baud_rate = DFP_BAUDRATE,
        .data_bits = UART_DATA_BIT_8,
        .stop_bits = UART_STOP_BIT_1,
        .parity = UART_PARITY_NONE,
        .flow_ctrl = UART_FLOW_CTRL_NONE
    };

    uart_pin_config_t pin_cfg = {
        .tx_pin = DFP_TX_PIN,
        .rx_pin = DFP_RX_PIN,
        .cts_pin = PIN_NONE,
        .rts_pin = PIN_NONE
    };

    uart_buffer_config_t buf_cfg = {
        .rx_buffer = g_dfp_rx_buf,
        .rx_buffer_size = DFP_RX_BUF_SIZE
    };

    uapi_uart_deinit(DFP_UART_BUS);
    ret = uapi_uart_init(DFP_UART_BUS, &pin_cfg, &attr, NULL, &buf_cfg);
    if(ret != ERRCODE_SUCC){
        osal_printk("[DFP] UART2 init fail, ret=0x%08x\r\n", ret);
        return ret;
    }

    // 上电软复位
    osal_msleep(1200);
    dfp_send_cmd(DFP_CMD_RESET, 0);
    osal_msleep(2000);

    dfplayer_set_volume(30);
    osal_msleep(100);
    dfplayer_stop();

    osal_printk("[DFP] Init success, UART2, TX=GPIO8, RX=GPIO7\r\n");
    return ERRCODE_SUCC;
}

void dfplayer_set_volume(uint8_t vol)
{
    if(vol > 30) vol = 30;
    dfp_send_cmd(DFP_CMD_SET_VOL, vol);
}

void dfplayer_play_track(uint8_t track)
{
    if(track == 0) track = 1;
    dfp_send_cmd(DFP_CMD_PLAY_ID, track);
}

void dfplayer_stop(void)
{
    dfp_send_cmd(DFP_CMD_STOP, 0);
}