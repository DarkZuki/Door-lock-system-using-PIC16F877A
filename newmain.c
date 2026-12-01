/*
 * KHOA CUA RFID + MAT KHAU - PIC16F877A - XC8 - thach anh 4MHz (XT)
 *
 * SO DO CHAN:
 *   LCD I2C (PCF8574) : SDA = RD6, SCL = RD7        (I2C mem)
 *   Keypad 3x4        : RB0-RB3 = hang 1-4, RB4-RB6 = cot 0-2
 *   RC522 (SPI mem)   : SS = RC6, SCK = RC5, MOSI = RC4, MISO = RD3, RST = RD2
 *   Nut chuc nang     : F1 = RC0, F2 = RC1, F3 = RC2, F4 = RC3 (nhan = muc 0, tro keo len ngoai)
 *   Khoa solenoid     : RE0   (muc 1 = mo khoa)
 *   Buzzer            : RE1
 *   Servo             : RE2
 *   LED do (sai)      : RD4
 *   LED xanh (dung)   : RD5
 *
 * CACH DUNG:
 *   Mo cua : nhap MK roi bam #, hoac quet the (chi can 1 trong 2)
 *   F1 : menu doi MK  (1 = MK khoa cua, 2 = MK quan tri)
 *   F2 : them the     (quet lien tiep, * de thoat)
 *   F3 : menu xoa the (1 = xoa 1 the, 2 = xoa tat ca)
 *   F4 : khoa cua ngay
 *   Keypad: # = dong y, * = xoa 1 ky tu (o trong thi la huy)
 */

#pragma config FOSC = XT        // thach anh 4MHz
#pragma config WDTE = ON        // watchdog bat: tu reset neu chuong trinh bi treo
#pragma config PWRTE = ON
#pragma config BOREN = ON
#pragma config LVP = OFF        // tat LVP de RB3 dung lam IO binh thuong
#pragma config CPD = OFF
#pragma config WRT = OFF
#pragma config CP = OFF

#include <xc.h>
#include <stdint.h>
#include <string.h>

#define _XTAL_FREQ 4000000

/* ================= 1. CAU HINH ================= */
#define PW_MIN        4         // mat khau toi thieu 4 so
#define PW_MAX        8         // mat khau toi da 8 so
#define MAX_CARDS     20        // so the toi da
#define OPEN_SEC      10        // cua mo bao lau thi tu khoa (giay)
#define MAX_FAIL      3         // sai bao nhieu lan thi bi khoa tam
#define LOCKOUT_SEC   30        // thoi gian khoa tam (giay)
#define LCD_ADDR      0x4E      // dia chi I2C LCD (PCF8574A thi doi thanh 0x7E)

#define SOLENOID      RE0
#define BUZZER        RE1
#define SERVO         RE2
#define LED_RED       0x10      // RD4
#define LED_GRN       0x20      // RD5
#define RC_RST        0x04      // RD2

/* dia chi EEPROM */
#define EE_MAGIC_ADDR 0         // byte danh dau da nap gia tri mac dinh
#define EE_MAGIC      0x5A
#define USER_PW_ADDR  1         // MK khoa cua: [do dai][ky tu...]
#define ADMIN_PW_ADDR 10        // MK quan tri
#define CARD_BASE     32        // moi the 5 byte: 4 byte UID + 1 byte co
#define CARD_FLAG     0xA5      // co = 0xA5 la o the dang dung
#define SLOT(n)       ((uint8_t)(CARD_BASE + ((n) - 1) * 5))

/* ================= 2. THOI GIAN VA DAU RA ================= */
static volatile uint16_t ticks;     // dem 1ms, tang trong ngat Timer2
static uint8_t pd;                  // ban sao PORTD (xem ghi chu portd)

void __interrupt() isr(void)
{
    if (TMR2IF) { TMR2IF = 0; ticks++; }
}

static uint16_t millis(void)
{
    uint16_t t;
    GIE = 0; t = ticks; GIE = 1;
    return t;
}

static void delay_ms(uint16_t ms)
{
    while (ms--) { __delay_ms(1); CLRWDT(); }
}

/* Ghi PORTD qua bien pd. Khong dung RD4 = 1 truc tiep vi PIC doc-sua-ghi ca cong,
 * se lam RD6/RD7 (I2C) bi ghi nham muc 1. RD6/RD7 luon = 0 trong pd. */
static void portd(uint8_t mask, uint8_t on)
{
    if (on) pd |= mask; else pd &= (uint8_t)~mask;
    PORTD = pd;
}

static void beep(uint16_t ms)
{
    BUZZER = 1; delay_ms(ms); BUZZER = 0;
}

static void beep3(void)             // 3 tieng bip = bao loi
{
    uint8_t i;
    for (i = 0; i < 3; i++) { beep(120); delay_ms(100); }
}

/* Servo: gui khoang 25 xung 50Hz (1ms = dong, 2ms = mo) roi thoi */
static void servo_go(uint8_t open)
{
    uint8_t i;
    for (i = 0; i < 25; i++)
    {
        SERVO = 1;
        if (open) __delay_us(2000); else __delay_us(1000);
        SERVO = 0;
        delay_ms(18);
    }
}

/* ================= 3. I2C MEM + LCD ================= */
#define SDA(x)      (TRISD6 = (x))      // 1 = tha noi (len cao nho tro keo), 0 = keo xuong thap
#define SCL(x)      (TRISD7 = (x))
#define I2C_DLY()   __delay_us(10)

static void i2c_start(void)
{
    SDA(1); SCL(1); I2C_DLY();
    SDA(0); I2C_DLY();
    SCL(0);
}

static void i2c_stop(void)
{
    SDA(0); I2C_DLY();
    SCL(1); I2C_DLY();
    SDA(1); I2C_DLY();
}

static void i2c_write(uint8_t d)
{
    uint8_t i;
    for (i = 0; i < 8; i++)
    {
        SDA((d & 0x80) ? 1 : 0);
        d <<= 1;
        I2C_DLY(); SCL(1); I2C_DLY(); SCL(0);
    }
    SDA(1); I2C_DLY(); SCL(1); I2C_DLY(); SCL(0);   // xung ACK, bo qua tra loi
}

/* PCF8574: P0=RS, P1=RW, P2=EN, P3=den nen, P4-P7=D4-D7 */
#define LCD_RS  0x01
#define LCD_EN  0x04
#define LCD_BL  0x08

static void lcd_send(uint8_t v, uint8_t rs)     // gui 1 byte (lenh hoac du lieu)
{
    uint8_t hi = (uint8_t)((v & 0xF0) | LCD_BL | rs);
    uint8_t lo = (uint8_t)(((v << 4) & 0xF0) | LCD_BL | rs);
    i2c_start();
    i2c_write(LCD_ADDR);
    i2c_write(hi | LCD_EN); i2c_write(hi);
    i2c_write(lo | LCD_EN); i2c_write(lo);
    i2c_stop();
}

static void lcd_nib(uint8_t n)                  // gui 1 nibble (chi dung luc khoi tao)
{
    uint8_t d = (uint8_t)((n << 4) | LCD_BL);
    i2c_start();
    i2c_write(LCD_ADDR);
    i2c_write(d | LCD_EN); i2c_write(d);
    i2c_stop();
}

#define lcd_data(c)     lcd_send((uint8_t)(c), LCD_RS)
#define lcd_goto(r, c)  lcd_send((uint8_t)(0x80 + ((r) << 6) + (c)), 0)

static void lcd_cmd(uint8_t c)
{
    lcd_send(c, 0);
    if (c <= 3) __delay_ms(2);                  // lenh xoa man hinh can ~2ms
}

static void lcd_init(void)
{
    __delay_ms(50);
    lcd_nib(3); __delay_ms(5);
    lcd_nib(3); __delay_us(150);
    lcd_nib(3); __delay_us(150);
    lcd_nib(2);                                 // chuyen sang che do 4 bit
    lcd_cmd(0x28);                              // 2 dong, font 5x8
    lcd_cmd(0x0C);                              // bat hien thi, tat con tro
    lcd_cmd(0x06);
    lcd_cmd(0x01);                              // xoa man hinh
}

static void lcd_line(uint8_t row, const char *s)    // in 1 dong, tu dong xoa phan thua
{
    uint8_t n = 0;
    lcd_goto(row, 0);
    while (*s && n < 16) { lcd_data(*s++); n++; }
    while (n++ < 16) lcd_data(' ');
}

static void lcd_num2(uint8_t n)                 // in so 2 chu so (00-99)
{
    lcd_data('0' + n / 10);
    lcd_data('0' + n % 10);
}

static const char hexd[] = "0123456789ABCDEF";

static void lcd_uid(const uint8_t *u)           // in 4 byte UID dang hex
{
    uint8_t i;
    for (i = 0; i < 4; i++)
    {
        lcd_data(hexd[u[i] >> 4]);
        lcd_data(hexd[u[i] & 15]);
    }
}

static void show(const char *a, const char *b, uint16_t ms)     // hien 2 dong roi cho
{
    lcd_line(0, a);
    lcd_line(1, b);
    delay_ms(ms);
}

/* ================= 4. KEYPAD + NUT CHUC NANG ================= */
static const char keymap[4][3] = {
    {'1', '2', '3'}, {'4', '5', '6'}, {'7', '8', '9'}, {'*', '0', '#'}
};
static char    kp_last;         // phim dang giu (de khong lap lai)
static uint8_t fk_last;

static char keypad_scan(void)   // tra ve phim dang nhan, 0 neu khong co
{
    uint8_t r, c, col;
    for (r = 0; r < 4; r++)
    {
        PORTB = (uint8_t)~(1 << r);             // keo hang r xuong 0
        __delay_us(20);
        col = (PORTB >> 4) & 7;                 // doc 3 cot, cot nao = 0 la co phim
        if (col != 7)
        {
            for (c = 0; c < 3; c++) if (!(col & (1 << c))) break;
            PORTB = 0xFF;
            return keymap[r][c];
        }
    }
    PORTB = 0xFF;
    return 0;
}

static char key_poll(void)      // tra ve phim vua moi nhan (1 lan), khong thi 0
{
    char k;
    CLRWDT();
    k = keypad_scan();
    if (k == 0) { kp_last = 0; return 0; }
    if (k == kp_last) return 0;
    __delay_ms(20);                             // chong rung
    if (keypad_scan() != k) return 0;
    kp_last = k;
    return k;
}

static char key_wait(uint16_t ms)               // cho phim toi da ms, het gio tra ve 0
{
    uint16_t t0 = millis();
    char k;
    while ((uint16_t)(millis() - t0) < ms)
    {
        k = key_poll();
        if (k) return k;
    }
    return 0;
}

static uint8_t fkey_scan(void)
{
    if (!RC0) return 1;
    if (!RC1) return 2;
    if (!RC2) return 3;
    if (!RC3) return 4;
    return 0;
}

static uint8_t fkey_event(void)                 // tra ve F1..F4 khi vua nhan, khong thi 0
{
    uint8_t f = fkey_scan();
    if (f == 0) { fk_last = 0; return 0; }
    if (f == fk_last) return 0;
    __delay_ms(20);
    if (fkey_scan() != f) return 0;
    fk_last = f;
    return f;
}

/* ================= 5. RC522 (SPI MEM) ================= */
#define RC_SS    RC6
#define RC_SCK   RC5
#define RC_MOSI  RC4
#define RC_MISO  RD3

/* thanh ghi RC522 */
#define CommandReg   0x01
#define CommIEnReg   0x02
#define CommIrqReg   0x04
#define ErrorReg     0x06
#define FIFODataReg  0x09
#define FIFOLevelReg 0x0A
#define BitFramingReg 0x0D
#define ModeReg      0x11
#define TxControlReg 0x14
#define TxASKReg     0x15
#define TModeReg     0x2A
#define TPrescalerReg 0x2B
#define TReloadRegH  0x2C
#define TReloadRegL  0x2D
#define VersionReg   0x37

static uint8_t spi_xfer(uint8_t d)              // gui/nhan 1 byte, MSB truoc
{
    uint8_t i;
    for (i = 0; i < 8; i++)
    {
        RC_MOSI = (d & 0x80) ? 1 : 0;
        d <<= 1;
        RC_SCK = 1;
        if (RC_MISO) d |= 1;
        RC_SCK = 0;
    }
    return d;
}

static void rc_write(uint8_t reg, uint8_t val)
{
    RC_SS = 0;
    spi_xfer((uint8_t)(reg << 1));
    spi_xfer(val);
    RC_SS = 1;
}

static uint8_t rc_read(uint8_t reg)
{
    uint8_t v;
    RC_SS = 0;
    spi_xfer((uint8_t)((reg << 1) | 0x80));
    v = spi_xfer(0);
    RC_SS = 1;
    return v;
}

static void rc_init(void)
{
    RC_SS = 1; RC_SCK = 0;
    portd(RC_RST, 0); delay_ms(5);              // reset cung
    portd(RC_RST, 1); delay_ms(50);
    rc_write(CommandReg, 0x0F);                 // reset mem
    delay_ms(50);
    rc_write(TModeReg, 0x8D);                   // timeout ~25ms
    rc_write(TPrescalerReg, 0x3E);
    rc_write(TReloadRegH, 0);
    rc_write(TReloadRegL, 30);
    rc_write(TxASKReg, 0x40);
    rc_write(ModeReg, 0x3D);
    rc_write(TxControlReg, rc_read(TxControlReg) | 0x03);   // bat anten
}

/* Gui len byte trong buf toi the, nhan tra loi vao lai buf (toi da 5 byte).
 * bits = so bit cuoi cua byte cuoi (7 cho lenh REQA, 0 cho cac lenh khac).
 * Tra ve so byte nhan duoc, 0 neu loi hoac khong co the. */
static uint8_t rc_xfer(uint8_t *buf, uint8_t len, uint8_t bits)
{
    uint8_t i, n = 0;
    uint16_t w = 2000;                          // gioi han so lan doi, tranh treo

    rc_write(CommIEnReg, 0xF7);
    rc_write(CommIrqReg, 0x7F);                 // xoa co ngat
    rc_write(FIFOLevelReg, 0x80);               // xoa FIFO
    rc_write(CommandReg, 0x00);
    for (i = 0; i < len; i++) rc_write(FIFODataReg, buf[i]);
    rc_write(BitFramingReg, bits);
    rc_write(CommandReg, 0x0C);                 // Transceive
    rc_write(BitFramingReg, (uint8_t)(0x80 | bits));    // bat dau gui

    while (w--)
    {
        i = rc_read(CommIrqReg);
        if (i & 0x30) break;                    // nhan xong
        if (i & 0x01) return 0;                 // het gio, khong co the
    }
    if (w == 0xFFFF || (rc_read(ErrorReg) & 0x1B)) return 0;

    n = rc_read(FIFOLevelReg);
    if (n > 5) n = 5;
    for (i = 0; i < n; i++) buf[i] = rc_read(FIFODataReg);
    return n;
}

static uint8_t card_read(uint8_t *uid)          // doc UID 4 byte, tra ve 1 neu co the
{
    uint8_t b[5], i;
    CLRWDT();
    b[0] = 0x26;                                // REQA: hoi co the nao khong
    if (rc_xfer(b, 1, 7) != 2) return 0;
    b[0] = 0x93; b[1] = 0x20;                   // chong va cham, lay UID
    if (rc_xfer(b, 2, 0) != 5) return 0;
    if ((b[0] ^ b[1] ^ b[2] ^ b[3]) != b[4]) return 0;      // kiem tra byte checksum
    for (i = 0; i < 4; i++) uid[i] = b[i];
    return 1;
}

/* Tra ve 1 DUNG 1 LAN khi co the moi dat vao. The de yen thi khong bao lai.
 * Can vai lan doc hut lien tiep moi coi la the da lay ra. */
static uint8_t card_here;
static uint8_t card_miss;
static uint8_t card_new(uint8_t *uid)
{
    if (!card_read(uid))
    {
        if (card_miss < 3) card_miss++; else card_here = 0;
        return 0;
    }
    card_miss = 0;
    if (card_here) return 0;
    card_here = 1;
    return 1;
}

/* ================= 6. EEPROM, MAT KHAU, THE ================= */
static uint8_t ee_read(uint8_t a)
{
    EEADR = a;
    EECON1bits.EEPGD = 0;
    EECON1bits.RD = 1;
    return EEDATA;
}

static void ee_write(uint8_t a, uint8_t v)
{
    if (ee_read(a) == v) return;                // khong doi thi khong ghi, do mon EEPROM
    EEADR = a; EEDATA = v;
    EECON1bits.EEPGD = 0;
    EECON1bits.WREN = 1;
    GIE = 0;
    EECON2 = 0x55; EECON2 = 0xAA;
    EECON1bits.WR = 1;
    GIE = 1;
    while (EECON1bits.WR) CLRWDT();
    EECON1bits.WREN = 0;
}

static void pw_get(uint8_t a, char *out)
{
    uint8_t n = ee_read(a), i;
    if (n > PW_MAX) n = 0;
    for (i = 0; i < n; i++) out[i] = (char)ee_read((uint8_t)(a + 1 + i));
    out[n] = 0;
}

static void pw_set(uint8_t a, const char *s)
{
    uint8_t n = (uint8_t)strlen(s), i;
    ee_write(a, n);
    for (i = 0; i < n; i++) ee_write((uint8_t)(a + 1 + i), (uint8_t)s[i]);
}

static uint8_t pw_ok(uint8_t a, const char *s)  // 1 neu s trung voi MK luu o a
{
    char t[PW_MAX + 1];
    pw_get(a, t);
    return strcmp(t, s) == 0;
}

static uint8_t card_used(uint8_t n)
{
    return ee_read((uint8_t)(SLOT(n) + 4)) == CARD_FLAG;
}

static uint8_t card_count(void)
{
    uint8_t n, c = 0;
    for (n = 1; n <= MAX_CARDS; n++) c += card_used(n);
    return c;
}

static uint8_t card_find(const uint8_t *uid)    // tra ve so the (1..20), 0 = khong co
{
    uint8_t n, i;
    for (n = 1; n <= MAX_CARDS; n++)
    {
        if (!card_used(n)) continue;
        for (i = 0; i < 4 && ee_read((uint8_t)(SLOT(n) + i)) == uid[i]; i++);
        if (i == 4) return n;
    }
    return 0;
}

static uint8_t card_add(const uint8_t *uid)     // luu vao o trong nho nhat, tra ve so the, 0 = day
{
    uint8_t n, i;
    for (n = 1; n <= MAX_CARDS; n++)
    {
        if (card_used(n)) continue;
        for (i = 0; i < 4; i++) ee_write((uint8_t)(SLOT(n) + i), uid[i]);
        ee_write((uint8_t)(SLOT(n) + 4), CARD_FLAG);    // ghi co sau cung
        return n;
    }
    return 0;
}

static void card_del(uint8_t n)
{
    ee_write((uint8_t)(SLOT(n) + 4), 0xFF);
}

static void eeprom_init(void)                   // lan dau chay: nap mat khau mac dinh
{
    uint8_t n;
    if (ee_read(EE_MAGIC_ADDR) == EE_MAGIC) return;
    pw_set(USER_PW_ADDR, "1234");
    pw_set(ADMIN_PW_ADDR, "123456");
    for (n = 1; n <= MAX_CARDS; n++) card_del(n);
    ee_write(EE_MAGIC_ADDR, EE_MAGIC);
}

/* ================= 7. CUA, NHAP LIEU, XAC THUC ================= */
static uint8_t  door_open;
static uint16_t open_t;                         // thoi diem mo cua
static uint8_t  fail_cnt;                       // so lan sai lien tiep
static uint8_t  lock_flag;                      // 1 = can khoa tam (xu ly o ui_idle)
static char     pw_buf[PW_MAX + 1];             // MK dang go o man hinh chinh
static uint8_t  pw_len;

static void door_set(uint8_t open)
{
    if (open)
    {
        SOLENOID = 1; portd(LED_GRN, 1);
        servo_go(1);
        open_t = millis();
    }
    else
    {
        SOLENOID = 0; portd(LED_GRN, 0);        // khoa solenoid truoc cho an toan
        servo_go(0);
    }
    door_open = open;
}

static uint8_t door_left(void)                  // so giay con lai truoc khi tu khoa
{
    uint16_t s = (uint16_t)(millis() - open_t) / 1000;
    return (s >= OPEN_SEC) ? 0 : (uint8_t)(OPEN_SEC - s);
}

static void lockout(void);

static void ui_idle(void)                       // ve lai man hinh cho
{
    char l[17];
    uint8_t i;
    if (lock_flag) { lock_flag = 0; lockout(); }    // khoa tam o day de ngan xep PIC khong bi sau qua 8 tang
    lcd_line(0, door_open ? "CUA DANG MO" : "CUA DANG KHOA");
    if (pw_len)
    {
        strcpy(l, "MK: ");
        for (i = 0; i < pw_len; i++) l[4 + i] = '*';
        l[4 + pw_len] = 0;
        lcd_line(1, l);
    }
    else if (door_open) lcd_line(1, "F4=Khoa  Con 00s");
    else                lcd_line(1, "Nhap MK/Quet the");
    if (door_open && !pw_len) { lcd_goto(1, 13); lcd_num2(door_left()); }
}

static void lockout(void)                       // khoa tam, dem nguoc tren LCD
{
    uint8_t s;
    if (door_open) door_set(0);                 // dang khoa tam thi cua phai dong
    portd(LED_RED, 1);
    beep(500);
    show("SAI QUA 3 LAN!", "Thu lai sau 00s", 0);
    for (s = LOCKOUT_SEC; s > 0; s--)
    {
        lcd_goto(1, 12); lcd_num2(s);
        delay_ms(1000);
    }
    portd(LED_RED, 0);
}

static void deny(void)                          // bao sai: den do + 3 tieng bip, dem so lan sai
{
    portd(LED_RED, 1);
    beep3();
    delay_ms(500);
    portd(LED_RED, 0);
    if (++fail_cnt >= MAX_FAIL) { fail_cnt = 0; lock_flag = 1; }
}

static void grant(const char *who)              // mo cua
{
    fail_cnt = 0;
    lcd_line(0, "MO CUA - MOI VAO");
    lcd_line(1, who);
    beep(100);
    door_set(1);
    delay_ms(1000);
}

/* Nhap so tren dong 2. Tra ve 1 neu bam #, 0 neu huy (* khi o trong) hoac het gio.
 * hide = 1 thi hien dau * thay cho so */
static uint8_t get_input(char *buf, uint8_t maxlen, uint8_t hide, const char *prefix)
{
    char l[17], k;
    uint8_t len = 0, i, p;

    buf[0] = 0;
    for (;;)
    {
        p = (uint8_t)strlen(prefix);
        strcpy(l, prefix);
        for (i = 0; i < len; i++) l[p + i] = hide ? '*' : buf[i];
        l[p + len] = '_';
        l[p + len + 1] = 0;
        lcd_line(1, l);

        k = key_wait(30000);
        if (k == 0) return 0;                           // het gio
        if (k >= '0' && k <= '9') { if (len < maxlen) { buf[len++] = k; buf[len] = 0; } }
        else if (k == '*') { if (len == 0) return 0; buf[--len] = 0; }
        else if (k == '#' && len > 0) return 1;
    }
}

static uint8_t menu2(const char *a, const char *b)  // chon 1 hoac 2, * hoac het gio = 0
{
    char k;
    lcd_line(0, a);
    lcd_line(1, b);
    do k = key_wait(15000); while (k && k != '1' && k != '2' && k != '*');
    return (k == '1') ? 1 : (k == '2') ? 2 : 0;
}

static uint8_t admin_auth(const char *title)    // yeu cau nhap MK quan tri
{
    char b[PW_MAX + 1];
    lcd_line(0, title);
    if (!get_input(b, PW_MAX, 1, "MK QT: ")) { show("DA HUY", "", 700); return 0; }
    if (pw_ok(ADMIN_PW_ADDR, b)) { fail_cnt = 0; return 1; }
    show("SAI MK QUAN TRI!", "", 0);
    deny();
    return 0;
}

static void check_pw(void)                      // kiem tra MK go o man hinh chinh
{
    if (pw_ok(USER_PW_ADDR, pw_buf)) grant("Mat khau dung");
    else if (pw_ok(ADMIN_PW_ADDR, pw_buf)) grant("MK quan tri");
    else { show("SAI MAT KHAU!", "", 0); deny(); }
    pw_len = 0;
}

static void on_card(const uint8_t *uid)         // xu ly the vua quet o man hinh chinh
{
    char w[10];
    uint8_t n = card_find(uid);
    pw_len = 0;
    if (n)
    {
        strcpy(w, "The so ");
        w[7] = (char)('0' + n / 10); w[8] = (char)('0' + n % 10); w[9] = 0;
        grant(w);
        return;
    }
    lcd_line(0, "THE KHONG HOP LE");
    lcd_line(1, "UID:");
    lcd_goto(1, 4); lcd_uid(uid);
    deny();
}

/* ================= 8. CAC CHE DO QUAN TRI ================= */
static void change_pw(uint8_t is_admin)        // is_admin = 1: doi MK quan tri, 0: doi MK khoa cua
{
    char a[PW_MAX + 1], b[PW_MAX + 1];

    if (!admin_auth(is_admin ? "DOI MK QUAN TRI" : "DOI MK KHOA CUA")) return;
    lcd_line(0, "MK moi (4-8 so)");
    if (!get_input(a, PW_MAX, 1, "MK: ")) { show("DA HUY", "", 700); return; }
    if (strlen(a) < PW_MIN) { show("MK qua ngan!", "Can 4-8 chu so", 1500); return; }
    lcd_line(0, "Nhap lai MK moi");
    if (!get_input(b, PW_MAX, 1, "MK: ")) { show("DA HUY", "", 700); return; }
    if (strcmp(a, b)) { show("Khong khop!", "MK chua doi", 1500); return; }

    pw_set(is_admin ? ADMIN_PW_ADDR : USER_PW_ADDR, a);
    show("DOI MK", "THANH CONG", 2000);
}

static void add_card(void)                      // quet lien tiep nhieu the, * de thoat
{
    uint8_t uid[4], n;
    uint16_t t0;

    if (!admin_auth("THEM THE")) return;
    t0 = millis();
    show("Quet the moi...", "*=Thoat", 0);
    while ((uint16_t)(millis() - t0) < 20000)       // 20s khong lam gi thi thoat
    {
        if (key_poll() == '*') return;
        if (!card_new(uid)) continue;

        n = card_find(uid);
        if (n) lcd_line(0, "The da co! So");
        else
        {
            n = card_add(uid);
            if (!n) { show("Bo nho day!", "Hay xoa bot the", 2000); return; }
            lcd_line(0, "DA LUU THE SO");
        }
        lcd_goto(0, 14); lcd_num2(n);
        lcd_line(1, "UID:");
        lcd_goto(1, 4); lcd_uid(uid);
        delay_ms(2000);
        show("Quet the moi...", "*=Thoat", 0);
        t0 = millis();
    }
}

static void del_one(void)                       // xoa 1 the theo so
{
    char b[3], k;
    uint8_t n, uid[4], i;

    if (!admin_auth("XOA 1 THE")) return;
    while (card_count())
    {
        lcd_line(0, "Nhap so the 1-20");
        if (!get_input(b, 2, 0, "So: ")) { show("DA HUY", "", 700); return; }
        n = (b[1]) ? (uint8_t)((b[0] - '0') * 10 + (b[1] - '0')) : (uint8_t)(b[0] - '0');
        if (n < 1 || n > MAX_CARDS || !card_used(n))
        {
            show("Khong co the nay", "Nhap lai so khac", 1500);
            continue;
        }
        for (i = 0; i < 4; i++) uid[i] = ee_read((uint8_t)(SLOT(n) + i));
        lcd_line(0, ""); lcd_line(1, "#=Xoa  *=Huy");
        lcd_goto(0, 0); lcd_num2(n); lcd_data(' '); lcd_uid(uid);
        do k = key_wait(15000); while (k && k != '#' && k != '*');
        if (k == 0) return;
        if (k == '#')
        {
            card_del(n);
            lcd_line(0, "DA XOA THE SO");
            lcd_goto(0, 14); lcd_num2(n);
            lcd_line(1, "");
            delay_ms(1500);
        }
    }
    show("Chua co the nao", "", 1500);
}

static void del_all(void)                       // xoa het the, phai nhap MK quan tri 2 lan
{
    char t[17];
    uint8_t n;

    if (!admin_auth("XOA TAT CA THE")) return;
    n = card_count();
    if (!n) { show("Chua co the nao", "", 1500); return; }
    strcpy(t, "XOA HET 00 THE!");
    t[8] = (char)('0' + n / 10); t[9] = (char)('0' + n % 10);
    if (!admin_auth(t)) return;                 // nhap lan nua de xac nhan
    for (n = 1; n <= MAX_CARDS; n++) card_del(n);
    show("DA XOA TAT CA", "THE", 2000);
}

/* ================= 9. KHOI TAO VA CHUONG TRINH CHINH ================= */
static void hw_init(void)
{
    ADCON1 = 0x06;              // tat analog, moi chan la IO so (ke ca RE0-RE2)
    OPTION_REG = 0x0F;          // bat pull-up PORTB; watchdog ~2.3s
    TRISB = 0xF0;               // RB0-3 ra (hang), RB4-7 vao (cot)
    PORTB = 0xFF;
    TRISC = 0x8F;               // RC0-3 vao (F1-F4), RC4-6 ra (SPI), RC7 vao
    PORTC = 0x40;               // SS = 1
    TRISD = 0xC8;               // RD3 (MISO), RD6, RD7 (I2C) vao; cac chan con lai ra
    PORTD = 0;
    TRISE = 0;                  // RE0-RE2 ra (solenoid, buzzer, servo)
    PORTE = 0;

    PR2 = 249;                  // Timer2: 4MHz/4/4 = 250kHz, 250 nhip = 1ms
    T2CON = 0x05;
    TMR2IF = 0; TMR2IE = 1; PEIE = 1; GIE = 1;
}

void main(void)
{
    char k;
    uint8_t f, s, uid[4], left, last_left = 0xFF;
    uint16_t key_t = 0, scan_t = 0;

    hw_init();
    lcd_init();
    rc_init();
    eeprom_init();
    door_set(0);                // luon khoa cua khi khoi dong

    f = rc_read(VersionReg);
    show("KHOA CUA RFID", (f == 0 || f == 0xFF) ? "RC522 LOI!" : "San sang", 1500);
    ui_idle();

    for (;;)
    {
        /* ---- phim chuc nang ---- */
        f = fkey_event();
        if (f)
        {
            pw_len = 0;
            if (f < 4 && door_open) door_set(0);    // vao che do quan tri thi dong cua truoc
            if (f == 1)
            {
                s = menu2("1.MK khoa cua", "2.MK quan tri");
                if (s) change_pw(s == 2);
            }
            else if (f == 2) add_card();
            else if (f == 3)
            {
                s = menu2("1.Xoa 1 the", "2.Xoa tat ca the");
                if (s == 1) del_one(); else if (s == 2) del_all();
            }
            else if (door_open)
            {
                show("DA KHOA CUA", "", 0);
                door_set(0);
                delay_ms(800);
            }
            ui_idle();
        }

        /* ---- go mat khau ---- */
        k = key_poll();
        if (k)
        {
            key_t = millis();
            if (k >= '0' && k <= '9') { if (pw_len < PW_MAX) { pw_buf[pw_len++] = k; pw_buf[pw_len] = 0; } }
            else if (k == '*') { if (pw_len) pw_len--; }
            else if (pw_len) check_pw();                // phim #
            ui_idle();
        }
        if (pw_len && (uint16_t)(millis() - key_t) > 10000) { pw_len = 0; ui_idle(); }

        /* ---- quet the (moi 150ms, de phim luon nhay) ---- */
        if ((uint16_t)(millis() - scan_t) >= 150)
        {
            scan_t = millis();
            if (card_new(uid)) { on_card(uid); ui_idle(); }
        }

        /* ---- tu khoa cua ---- */
        if (door_open)
        {
            left = door_left();
            if (left == 0) { door_set(0); ui_idle(); }
            else if (left != last_left && !pw_len) { last_left = left; lcd_goto(1, 13); lcd_num2(left); }
        }
    }
}