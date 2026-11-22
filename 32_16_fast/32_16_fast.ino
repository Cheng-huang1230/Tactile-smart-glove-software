#define BAUD_RATE                 2000000
#define ROW_COUNT                 16
#define COLUMN_COUNT              32

#define PIN_ADC_INPUT             A0
//行选择器4067的输出引脚，将得到的电压模拟量送到ADC中
#define PIN_SHIFT_REGISTER_DATA   2
//D2口作为给高电平信号的接口，和时钟信号配合
#define PIN_SHIFT_REGISTER_CLOCK  3
//时钟信号接口，连续拉高，拉低，可以给进一个时钟脉冲，控制列选择器595进行电平的切换
#define PIN_MUX_CHANNEL_0         4  
#define PIN_MUX_CHANNEL_1         5
#define PIN_MUX_CHANNEL_2         6
#define PIN_MUX_CHANNEL_3         7
//对于4067输出引脚的选择控制脚。通过对所在行的序号二进制解析，获得对应的二进制数，给到选择器中控制接口输出到A0
#define PIN_MUX_INHIBIT_0         8 
#define PIN_MUX_INHIBIT_1         9
//这是面对有多个行选择器的情况，可以对第二个行选择器进行使能，对前一个进行禁用
#define SET_SR_DATA_HIGH()        PORTD|=B00000100
#define SET_SR_DATA_LOW()         PORTD&=~B00000100
#define SET_SR_CLK_HIGH()         PORTD|=B00001000
#define SET_SR_CLK_LOW()          PORTD&=~B00001000
//简短高效的对每一位进行操作（置1,0）ATmega328P 的 PORTD 是一个有 8 位的寄存器，每一位对应一个引脚：

#define ROWS_PER_MUX              16
#define MUX_COUNT                 1
#define CHANNEL_PINS_PER_MUX      4
//这一段对MUX（模拟多路复用器，即行选择器）进行宏定义，每个选择器16路，共1个，有四个控制通道。配合后续的程序可以实现对32路等多个行选择器的控制
#ifndef cbi
#define cbi(sfr, bit) (_SFR_BYTE(sfr) &= ~_BV(bit))
#endif
#ifndef sbi
#define sbi(sfr, bit) (_SFR_BYTE(sfr) |= _BV(bit))
#endif

int current_enabled_mux = MUX_COUNT - 1;  //init to number of last mux so enabled mux increments to first mux on first scan.

void setup()
{
  Serial.begin(BAUD_RATE);
  pinMode(PIN_ADC_INPUT, INPUT);
  pinMode(PIN_SHIFT_REGISTER_DATA, OUTPUT);
  pinMode(PIN_SHIFT_REGISTER_CLOCK, OUTPUT);
  pinMode(PIN_MUX_CHANNEL_0, OUTPUT);
  pinMode(PIN_MUX_CHANNEL_1, OUTPUT);
  pinMode(PIN_MUX_CHANNEL_2, OUTPUT);
  pinMode(PIN_MUX_CHANNEL_3, OUTPUT);
  pinMode(PIN_MUX_INHIBIT_0, OUTPUT);
  pinMode(PIN_MUX_INHIBIT_1, OUTPUT);

  sbi(ADCSRA,ADPS2);  //set ADC prescaler to CLK/16
  cbi(ADCSRA,ADPS1);
  cbi(ADCSRA,ADPS0);
}



void loop()
{
  // Optional start-of-frame marker (for resync)
  Serial.write(0xAA);
  Serial.write(0x55);
//发送两个二进制帧头字节
  for (int i = 0; i < ROW_COUNT; i++)
  {
    setRow(i);
    //这个选择行的作用实际上是在有多个行选择器的情况下对行选择器进行选择的
    shiftColumn(true);
    shiftColumn(false);
    //这个进行列选择的置真和假，实际上是给时钟脉冲，并给进serial一个高电平，这个1就随着链路向下传递了，每进行一遍列的读取，就新给一次
    for (int j = 0; j < COLUMN_COUNT; j++)
    {
      int raw_reading = analogRead(PIN_ADC_INPUT);
      // 10-bit (0–1023) -> 8-bit (0–255)
      byte send_reading = (byte)(raw_reading >> 2);
      //将10位的ADC转换位8位，若要修改，则需要改python代码的每帧数据包大小，ADC主频时钟等等
      Serial.write(send_reading);   // <--- binary, 1 byte per sensor
      //正好一个字节发送一个数据包
      shiftColumn(false);
      //D3给0（低电平）
    }
  }

  // No Serial.println(), no text formatting.
}


void setRow(int row_number)
{
  if((row_number % ROWS_PER_MUX) == 0) 
  {
    digitalWrite(PIN_MUX_INHIBIT_0 + current_enabled_mux, HIGH); 
    //函数作用是对（value1，value2）对前者引脚执行value2的操作。上述是置高电平 
    current_enabled_mux ++;
    if(current_enabled_mux >= MUX_COUNT)
    {
      current_enabled_mux = 0;
    }
    digitalWrite(PIN_MUX_INHIBIT_0 + current_enabled_mux, LOW); 
  }
  //总体来说是为了给拓展行选择器的一个接口，但我们只是使用一个，所以没必要
  for(int i = 0; i < CHANNEL_PINS_PER_MUX; i ++)
  {
    if(bitRead(row_number, i))
    {
      digitalWrite(PIN_MUX_CHANNEL_0 + i, HIGH);
    }
    else
    {
      digitalWrite(PIN_MUX_CHANNEL_0 + i, LOW);
    }
  }
  //nano对行选择器的行列选择代码，实际上做的事是把10进制转为二进制控制接口
}


void shiftColumn(boolean is_first)
{
  if(is_first)
  {
    SET_SR_DATA_HIGH();
    //D2置高（给一个高电平到ser）
  }
  SET_SR_CLK_HIGH();
  //D3置高（给脉冲到ser）
  SET_SR_CLK_LOW();
  if(is_first)
  {
    SET_SR_DATA_LOW();
  }
}

// void printFixed(byte value)
// {
//   Serial.print(value);
// }

