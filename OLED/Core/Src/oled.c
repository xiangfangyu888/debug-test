/*
 * oled.c
 *
 *  Created on: Sep 29, 2026
 *      Author: 123
 */
#include "oled.h"
#include <ctype.h>
#include <stddef.h>

/* CubeMX生成的I2C1句柄 */
extern I2C_HandleTypeDef hi2c1;

/* CubeMX生成的USART1句柄，自检结果通过它输出 */
extern UART_HandleTypeDef huart1;

/* I2C通信状态记录
 *
 * 每次传输的返回值都会被记下来。屏幕不亮时可以据此区分
 * 「线没接通」和「程序有问题」——以前这些返回值是直接丢掉的，
 * 所以接线错了屏幕也只是黑着，没有任何提示
 */
static uint32_t          OLED_ErrorCount = 0;      /* 累计失败次数 */
static HAL_StatusTypeDef OLED_LastStatus = HAL_OK; /* 最近一次传输的返回值 */

/* OLED显存
 *
 * 128 × 64
 * 每8个竖直像素占1个字节
 *
 * 128 × 64 / 8 = 1024字节
 */
static uint8_t OLED_Buffer[128][8];

/* 5×7字体
 *
 * 每个字形5列，每列1字节；bit0是最上面一行，bit7是最下面一行
 * 大写占满 0~6 行，小写占 2~6 行，g/j/p/q/y 的下伸部分用第 7 行(bit7)
 *
 * 索引表：
 *   0  ~ 25 : A-Z
 *   26 ~ 35 : 0-9
 *   36      : '>'
 *   37      : '-'
 *   38      : '='
 *   39      : '.'
 *   40      : ':'
 *   41      : '/'
 *   42      : '%'
 *   43 ~ 68 : a-z
 */
static const uint8_t Font5x7[69][5] =
{
    /* A */
    {0x7E,0x11,0x11,0x11,0x7E},

    /* B */
    {0x7F,0x49,0x49,0x49,0x36},

    /* C */
    {0x3E,0x41,0x41,0x41,0x22},

    /* D */
    {0x7F,0x41,0x41,0x22,0x1C},

    /* E */
    {0x7F,0x49,0x49,0x49,0x41},

    /* F */
    {0x7F,0x09,0x09,0x09,0x01},

    /* G */
    {0x3E,0x41,0x49,0x49,0x7A},

    /* H */
    {0x7F,0x08,0x08,0x08,0x7F},

    /* I */
    {0x00,0x41,0x7F,0x41,0x00},

    /* J */
    {0x20,0x40,0x41,0x3F,0x01},

    /* K */
    {0x7F,0x08,0x14,0x22,0x41},

    /* L */
    {0x7F,0x40,0x40,0x40,0x40},

    /* M */
    {0x7F,0x02,0x0C,0x02,0x7F},

    /* N */
    {0x7F,0x04,0x08,0x10,0x7F},

    /* O */
    {0x3E,0x41,0x41,0x41,0x3E},

    /* P */
    {0x7F,0x09,0x09,0x09,0x06},

    /* Q */
    {0x3E,0x41,0x51,0x21,0x5E},

    /* R */
    {0x7F,0x09,0x19,0x29,0x46},

    /* S */
    {0x46,0x49,0x49,0x49,0x31},

    /* T */
    {0x01,0x01,0x7F,0x01,0x01},

    /* U */
    {0x3F,0x40,0x40,0x40,0x3F},

    /* V */
    {0x1F,0x20,0x40,0x20,0x1F},

    /* W */
    {0x7F,0x20,0x18,0x20,0x7F},

    /* X */
    {0x63,0x14,0x08,0x14,0x63},

    /* Y */
    {0x03,0x04,0x78,0x04,0x03},

    /* Z */
    {0x61,0x51,0x49,0x45,0x43},

    /* 0 */
    {0x3E,0x45,0x49,0x51,0x3E},

    /* 1 */
    {0x00,0x41,0x7F,0x40,0x00},

    /* 2 */
    {0x42,0x61,0x51,0x49,0x46},

    /* 3 */
    {0x21,0x41,0x45,0x4B,0x31},

    /* 4 */
    {0x18,0x14,0x12,0x7F,0x10},

    /* 5 */
    {0x27,0x45,0x45,0x45,0x39},

    /* 6 */
    {0x3C,0x4A,0x49,0x49,0x30},

    /* 7 */
    {0x01,0x71,0x09,0x05,0x03},

    /* 8 */
    {0x36,0x49,0x49,0x49,0x36},

    /* 9 */
    {0x06,0x49,0x49,0x29,0x1E},

    /* > */
    {0x41,0x22,0x14,0x08,0x00},

    /* - */
    {0x08,0x08,0x08,0x08,0x08},

    /* = */
    {0x14,0x14,0x14,0x14,0x14},

    /* . */
    {0x00,0x00,0x60,0x60,0x00},

    /* : */
    {0x00,0x00,0x24,0x24,0x00},

    /* / */
    {0x40,0x30,0x08,0x06,0x01},

    /* % */
    {0x62,0x64,0x08,0x13,0x23},

    /* a */
    {0x20,0x54,0x54,0x54,0x78},

    /* b */
    {0x7F,0x44,0x44,0x44,0x38},

    /* c */
    {0x38,0x44,0x44,0x44,0x28},

    /* d */
    {0x38,0x44,0x44,0x44,0x7F},

    /* e */
    {0x38,0x54,0x54,0x54,0x18},

    /* f */
    {0x04,0x7E,0x05,0x05,0x00},

    /* g */
    {0x18,0xA4,0xA4,0xA4,0x7C},

    /* h */
    {0x7F,0x04,0x04,0x04,0x78},

    /* i */
    {0x00,0x00,0x7A,0x00,0x00},

    /* j */
    {0x00,0x80,0x80,0xFA,0x00},

    /* k */
    {0x7F,0x10,0x28,0x44,0x00},

    /* l */
    {0x00,0x7F,0x40,0x00,0x00},

    /* m */
    {0x7C,0x04,0x7C,0x04,0x7C},

    /* n */
    {0x7C,0x04,0x04,0x04,0x78},

    /* o */
    {0x38,0x44,0x44,0x44,0x38},

    /* p */
    {0xFC,0x24,0x24,0x24,0x18},

    /* q */
    {0x18,0x24,0x24,0x24,0xFC},

    /* r */
    {0x00,0x7C,0x04,0x04,0x08},

    /* s */
    {0x48,0x54,0x54,0x54,0x20},

    /* t */
    {0x04,0x7E,0x44,0x04,0x00},

    /* u */
    {0x3C,0x40,0x40,0x40,0x7C},

    /* v */
    {0x1C,0x20,0x40,0x20,0x1C},

    /* w */
    {0x3C,0x40,0x30,0x40,0x3C},

    /* x */
    {0x44,0x28,0x10,0x28,0x44},

    /* y */
    {0x9C,0xA0,0xA0,0x20,0x7C},

    /* z */
    {0x44,0x64,0x54,0x4C,0x44}
};


/* 记录一次I2C传输的结果 */
static void OLED_RecordStatus(HAL_StatusTypeDef status)
{
    OLED_LastStatus = status;

    if(status != HAL_OK)
    {
        OLED_ErrorCount++;
    }
}


/* 向OLED发送命令
 *
 * 返回值就是HAL_I2C_Master_Transmit的结果，含义：
 *   HAL_OK      -> 从机正常应答，通信没问题
 *   HAL_ERROR   -> 从机不应答(NACK)，多半是I2C地址不对
 *   HAL_TIMEOUT -> 总线超时，多半是没接上拉电阻或引脚被拉死
 */
static HAL_StatusTypeDef OLED_WriteCommand(uint8_t command)
{
    uint8_t data[2];
    HAL_StatusTypeDef status;

    data[0] = 0x00;       // 控制字节：后面是命令
    data[1] = command;

    status = HAL_I2C_Master_Transmit(
        &hi2c1,
        OLED_ADDR,
        data,
        2,
        OLED_I2C_TIMEOUT
    );

    OLED_RecordStatus(status);

    return status;
}


/* 向OLED发送数据，返回值含义同 OLED_WriteCommand */
static HAL_StatusTypeDef OLED_WriteData(uint8_t *data, uint16_t size)
{
    uint8_t buffer[129];
    HAL_StatusTypeDef status;

    buffer[0] = 0x40;     // 控制字节：后面是显示数据

    for(uint16_t i = 0; i < size; i++)
    {
        buffer[i + 1] = data[i];
    }

    status = HAL_I2C_Master_Transmit(
        &hi2c1,
        OLED_ADDR,
        buffer,
        size + 1,
        OLED_I2C_TIMEOUT
    );

    OLED_RecordStatus(status);

    return status;
}


/* OLED初始化
 *
 * 返回I2C通信状态：
 *   HAL_OK    -> 初始化命令全部发送成功
 *   HAL_ERROR -> 至少有一条命令没发出去，屏不会显示，去查接线和地址
 *
 * 和原来一样直接 OLED_Init(); 忽略返回值也能编译
 */
HAL_StatusTypeDef OLED_Init(void)
{
    uint32_t errors_before = OLED_ErrorCount;

    HAL_Delay(100);

    OLED_WriteCommand(0xAE); // 关闭显示

    OLED_WriteCommand(0x20); // 设置内存寻址模式
    OLED_WriteCommand(0x02); // Page Addressing Mode

    OLED_WriteCommand(0xB0); // 设置页地址

    OLED_WriteCommand(0xC8); // COM扫描方向

    OLED_WriteCommand(0x00); // 低列地址
    OLED_WriteCommand(0x10); // 高列地址

    OLED_WriteCommand(0x40); // 设置显示起始行

    OLED_WriteCommand(0x81); // 对比度
    OLED_WriteCommand(0x7F);

    OLED_WriteCommand(0xA1); // 段重映射

    OLED_WriteCommand(0xA6); // 正常显示

    OLED_WriteCommand(0xA8); // 设置多路复用
    OLED_WriteCommand(0x3F);

    OLED_WriteCommand(0xA4); // 使用RAM内容显示

    OLED_WriteCommand(0xD3); // 设置显示偏移
    OLED_WriteCommand(0x00);

    OLED_WriteCommand(0xD5); // 设置显示时钟
    OLED_WriteCommand(0x80);

    OLED_WriteCommand(0xD9); // 设置预充电
    OLED_WriteCommand(0xF1);

    OLED_WriteCommand(0xDA); // 设置COM引脚
    OLED_WriteCommand(0x12);

    OLED_WriteCommand(0xDB); // 设置VCOMH
    OLED_WriteCommand(0x40);

    OLED_WriteCommand(0x8D); // 电荷泵
    OLED_WriteCommand(0x14);

    OLED_WriteCommand(0xAF); // 打开显示

    OLED_Clear();
    OLED_Update();

    /* 初始化过程中只要有一条命令失败，就说明屏没有正常应答 */
    return (OLED_ErrorCount == errors_before) ? HAL_OK : HAL_ERROR;
}


/* 清空显存 */
void OLED_Clear(void)
{
    for(uint8_t page = 0; page < 8; page++)
    {
        for(uint8_t x = 0; x < 128; x++)
        {
            OLED_Buffer[x][page] = 0x00;
        }
    }
}


/* 刷新整个OLED */
void OLED_Update(void)
{
    uint8_t data[128];

    for(uint8_t page = 0; page < 8; page++)
    {
        OLED_WriteCommand(0xB0 + page);
        OLED_WriteCommand(0x00);
        OLED_WriteCommand(0x10);

        for(uint8_t x = 0; x < 128; x++)
        {
            data[x] = OLED_Buffer[x][page];
        }

        OLED_WriteData(data, 128);
    }
}

/* 设置光标
 *
 * x：横坐标 0~127
 * y：页 0~7
 */
void OLED_SetCursor(uint8_t x, uint8_t y)
{
    OLED_WriteCommand(0xB0 + y);

    OLED_WriteCommand(
        0x00 + (x & 0x0F)
    );

    OLED_WriteCommand(
        0x10 + ((x >> 4) & 0x0F)
    );
}


/* 显示一个字符 */
void OLED_ShowChar(uint8_t x, uint8_t y, char ch)
{
    uint8_t index;

    /* 越界保护：一个字符占6列（5列字形+1列间隔），纵向共8页
     * 不加判断的话 x 接近右边缘时会写穿 OLED_Buffer
     */
    if((x + 5) >= OLED_WIDTH || y >= (OLED_HEIGHT / 8))
    {
        return;
    }

    /* 空格 */
    if(ch == ' ')
    {
        OLED_Buffer[x][y] = 0x00;
        x++;

        for(uint8_t i = 0; i < 5; i++)
        {
            OLED_Buffer[x + i][y] = 0x00;
        }

        return;
    }

    /* A-Z */
    if(ch >= 'A' && ch <= 'Z')
    {
        index = ch - 'A';
    }

    /* a-z（字库里有独立的小写字形，不再转成大写） */
    else if(ch >= 'a' && ch <= 'z')
    {
        index = ch - 'a' + 43;
    }

    /* 0-9 */
    else if(ch >= '0' && ch <= '9')
    {
        index = ch - '0' + 26;
    }

    /* > */
    else if(ch == '>')
    {
        index = 36;
    }

    /* - （负号，OLED_Number 显示负数时用） */
    else if(ch == '-')
    {
        index = 37;
    }

    /* = */
    else if(ch == '=')
    {
        index = 38;
    }

    /* . */
    else if(ch == '.')
    {
        index = 39;
    }

    /* : */
    else if(ch == ':')
    {
        index = 40;
    }

    /* / */
    else if(ch == '/')
    {
        index = 41;
    }

    /* % */
    else if(ch == '%')
    {
        index = 42;
    }

    /* 不支持的字符：画成空白
     *
     * 这里原来是 index = 0，等于把不认识的字符显示成 'A'，
     * 看上去像本来就要显示那个字母，排查问题时会被误导
     */
    else
    {
        for(uint8_t i = 0; i < 6; i++)
        {
            OLED_Buffer[x + i][y] = 0x00;
        }

        return;
    }

    /* 写入5列字体 */
    for(uint8_t i = 0; i < 5; i++)
    {
        OLED_Buffer[x + i][y] = Font5x7[index][i];
    }

    /* 字符之间留一列空白 */
    OLED_Buffer[x + 5][y] = 0x00;
}


/* 显示字符串 */
void OLED_ShowString(uint8_t x, uint8_t y, char *str)
{
    while(*str != '\0')
    {
        OLED_ShowChar(x, y, *str);

        x += 6;

        str++;

        /* 一行显示不下了 */
        if(x > 122)
        {
            x = 0;
            y++;

            if(y > 7)
            {
                break;
            }
        }
    }
}


/* 显示一个整数
 *
 * x：横坐标 0~127
 * y：页 0~7
 * number：要显示的数字，支持负数
 *
 * 宽度自动适应：只占实际需要的位数，超出一行右边缘的部分会被截断
 * 调用后需要 OLED_Update() 才会真正显示到屏幕上
 */
void OLED_Number(uint8_t x, uint8_t y, int32_t number)
{
    char     text[12];
    uint8_t  count = 0;
    uint8_t  negative = 0;
    uint32_t value;

    /* 取绝对值
     * INT32_MIN 直接取反会溢出，所以先 +1 再取反，最后补回 1
     */
    if(number < 0)
    {
        negative = 1;
        value = (uint32_t)(-(number + 1)) + 1u;
    }
    else
    {
        value = (uint32_t)number;
    }

    /* 从低位到高位逐位取出，此时 text 里是倒序的
     * int32_t 最多 10 位，text[12] 足够放下 10 位数字加负号
     */
    do
    {
        text[count++] = (char)('0' + (value % 10u));
        value /= 10u;
    } while(value != 0u && count < 10u);

    /* 负号放倒序数组的最后，输出时正好在最前面 */
    if(negative != 0)
    {
        text[count++] = '-';
    }

    /* 倒序输出，得到正常顺序的数字 */
    while(count > 0)
    {
        count--;

        OLED_ShowChar(x, y, text[count]);

        x += 6;

        /* 右边缘放不下了，剩下的位数直接丢弃 */
        if(x >= OLED_WIDTH)
        {
            break;
        }
    }
}


/* ==========================================================================
 * I2C自检
 *
 * 屏幕不亮时用下面这些函数定位问题，不需要示波器。
 * 结论通过 PC13 闪烁（板上LED）和串口输出给出。
 * 注意：本工程 USART1 被重映射到 PB6(TX)/PB7(RX)，串口线要接在这两个脚。
 * ========================================================================== */

/* 累计失败的I2C传输次数 */
uint32_t OLED_GetErrorCount(void)
{
    return OLED_ErrorCount;
}


/* 最近一次I2C传输的返回值 */
HAL_StatusTypeDef OLED_GetLastStatus(void)
{
    return OLED_LastStatus;
}


/* 探测某个7位地址上有没有器件应答
 *
 * address7：7位地址，就是模块资料上写的那个（比如0x3C）
 * 返回1表示有应答，0表示没有
 */
uint8_t OLED_Probe(uint8_t address7)
{
    /* HAL要的是8位地址，所以左移一位 */
    if(HAL_I2C_IsDeviceReady(&hi2c1,
                             (uint16_t)(address7 << 1),
                             OLED_PROBE_TRIALS,
                             OLED_I2C_TIMEOUT) == HAL_OK)
    {
        return 1;
    }

    return 0;
}


/* 扫描整条I2C总线
 *
 * found：存放找到的7位地址，容量至少为max
 * max  ：found最多能放几个
 * 返回找到的器件个数（可能大于max，但最多只写max个地址）
 *
 * 注意：总线空的时候每个地址都要等超时，大约要1秒
 */
uint8_t OLED_ScanBus(uint8_t *found, uint8_t max)
{
    uint8_t count = 0;

    for(uint8_t address7 = 0x08; address7 <= 0x77; address7++)
    {
        if(HAL_I2C_IsDeviceReady(&hi2c1,
                                 (uint16_t)(address7 << 1),
                                 1,
                                 OLED_SCAN_TIMEOUT) == HAL_OK)
        {
            if(found != NULL && count < max)
            {
                found[count] = address7;
            }

            count++;
        }
    }

    return count;
}


/* 把无符号数按十进制追加到缓冲区，返回新的写入位置 */
static uint8_t OLED_AppendU32(char *buf, uint8_t pos, uint32_t value)
{
    char    tmp[10];
    uint8_t n = 0;

    do
    {
        tmp[n++] = (char)('0' + (value % 10u));
        value /= 10u;
    } while(value != 0u && n < 10u);

    while(n > 0)
    {
        buf[pos++] = tmp[--n];
    }

    return pos;
}


/* 把字符串追加到缓冲区，返回新的写入位置 */
static uint8_t OLED_AppendStr(char *buf, uint8_t pos, const char *str)
{
    while(*str != '\0')
    {
        buf[pos++] = *str++;
    }

    return pos;
}


/* 通过串口输出当前的I2C状态（不探测，很快） */
void OLED_ReportUart(void)
{
    char    line[64];
    uint8_t n = 0;

    n = OLED_AppendStr(line, n, "OLED: err=");
    n = OLED_AppendU32(line, n, OLED_ErrorCount);
    n = OLED_AppendStr(line, n, " last=");
    n = OLED_AppendU32(line, n, (uint32_t)OLED_LastStatus);
    n = OLED_AppendStr(line, n, "\r\n");

    HAL_UART_Transmit(&huart1, (uint8_t *)line, n, OLED_I2C_TIMEOUT);
}


/* PC13闪灯：亮on_ms、灭off_ms，重复times次 */
static void OLED_BlinkPC13(uint8_t times, uint16_t on_ms, uint16_t off_ms)
{
    for(uint8_t i = 0; i < times; i++)
    {
        HAL_GPIO_TogglePin(GPIOC, GPIO_PIN_13);
        HAL_Delay(on_ms);
        HAL_GPIO_TogglePin(GPIOC, GPIO_PIN_13);
        HAL_Delay(off_ms);
    }
}


/* I2C自检，放在 OLED_Init() 之后调用
 *
 * 探测 0x3C 和 0x3D 两个常见地址，用PC13闪烁+串口给出结论：
 *   0x3C应答     -> 通信正常，不提示（屏不亮就是别的原因）
 *   只有0x3D应答 -> PC13慢闪3次：地址不对，把OLED_ADDR改成0x7A
 *   都不应答     -> PC13快闪10次：接线/上拉/供电有问题
 *
 * 返回1表示0x3C正常，0表示有问题
 */
uint8_t OLED_Diagnose(void)
{
    char    line[96];
    uint8_t n = 0;

    if(OLED_Probe(0x3C) != 0)     /* OLED_ADDR 0x78 对应的7位地址 */
    {
        n = OLED_AppendStr(line, n, "OLED: I2C OK, address 0x3C (0x78)\r\n");
        HAL_UART_Transmit(&huart1, (uint8_t *)line, n, OLED_I2C_TIMEOUT);
        return 1;
    }

    if(OLED_Probe(0x3D) != 0)     /* 少数模块用的地址 */
    {
        n = OLED_AppendStr(line, n, "OLED: only 0x3D answers, set OLED_ADDR to 0x7A\r\n");
        HAL_UART_Transmit(&huart1, (uint8_t *)line, n, OLED_I2C_TIMEOUT);

        OLED_BlinkPC13(3, 500, 500);   /* 慢闪3次：地址不对 */
        return 0;
    }

    n = OLED_AppendStr(line, n, "OLED: no device! check SCL=PB8 SDA=PB9 pull-up 3.3V GND\r\n");
    HAL_UART_Transmit(&huart1, (uint8_t *)line, n, OLED_I2C_TIMEOUT);

    OLED_BlinkPC13(10, 80, 120);       /* 快闪10次：线没通 */
    return 0;
}
