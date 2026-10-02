/*
 * oled.c
 *
 *  Created on: Sep 29, 2026
 *      Author: 123
 */
#include "oled.h"
#include <ctype.h>
#include <stdio.h>

/* CubeMX生成的I2C1句柄 */
extern I2C_HandleTypeDef hi2c1;

/* OLED显存
 *
 * 128 × 64
 * 每8个竖直像素占1个字节
 *
 * 128 × 64 / 8 = 1024字节
 */
static uint8_t OLED_Buffer[128][8];

/* 5×7字体
 * 第一部分：A-Z
 * 第二部分：0-9
 */
static const uint8_t Font5x7[37][5] =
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
    {0x41,0x22,0x14,0x08,0x00}
};


/* 向OLED发送命令 */
static void OLED_WriteCommand(uint8_t command)
{
    uint8_t data[2];

    data[0] = 0x00;       // 控制字节：后面是命令
    data[1] = command;

    HAL_I2C_Master_Transmit(
        &hi2c1,
        OLED_ADDR,
        data,
        2,
        100
    );
}


/* 向OLED发送数据 */
static void OLED_WriteData(uint8_t *data, uint16_t size)
{
    uint8_t buffer[129];

    buffer[0] = 0x40;     // 控制字节：后面是显示数据

    for(uint16_t i = 0; i < size; i++)
    {
        buffer[i + 1] = data[i];
    }

    HAL_I2C_Master_Transmit(
        &hi2c1,
        OLED_ADDR,
        buffer,
        size + 1,
        100
    );
}


/* OLED初始化 */
void OLED_Init(void)
{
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

    /* 小写字母转成大写 */
    if(ch >= 'a' && ch <= 'z')
    {
        ch = ch - 'a' + 'A';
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

    /* 不支持的字符 */
    else
    {
        index = 0;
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


/* 显示数字 */
void OLED_ShowNum(uint8_t x, uint8_t y, int num, uint8_t len)
{
    char buf[12];

    snprintf(buf, sizeof(buf), "%*d", (int)len, num);
    OLED_ShowString(x, y, buf);
}