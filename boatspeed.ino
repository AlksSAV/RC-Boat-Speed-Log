// =====================================================================
//  RC-Boat-Speed-Log — NMEA water speed sensor (paddlewheel log)
//
//  HOW TO ENABLE REVERSE (второй датчик Холла):
//    1. QUADRATURE_ENABLED 1 ниже.
//    2. Второй датчик Холла (такой же, с pull-up 10k или внутренним
//       pull-up) подключить на QUAD_PIN (D4).
//    3. Механика: второй датчик смещён ПО ХОДУ ВПЕРЁД относительно
//       основного на небольшой угол S, МЕНЬШИЙ дуги срабатывания магнита
//       (ориентировочно 15-45 град, примерно половина дуги). Тогда в
//       момент спада основного сигнала второй датчик:
//           HIGH = движение вперёд,  LOW = движение назад.
//       (90-градусный сдвиг фаз НЕ нужен: при коротком импульсе магнита
//       классическая квадратура не работает, а малый сдвиг - работает.)
//    4. Если знаки перепутаны - QUAD_DIR_INVERT 1.
//    5. Вывод: при ходе назад скорость в $VWVHW отрицательная
//       (например "$VWVHW,,T,,M,-1.20,N,-2.22,K*xx"). Контрольная сумма
//       считается как обычно (XOR символов между $ и *).
// =====================================================================

#include <EEPROM.h>
#include <math.h>

// ------------------- Переключатели возможностей -------------------
#define QUADRATURE_ENABLED 0   // 1 = второй датчик Холла (реверс), см. шапку
#define QUAD_PIN           4   // пин второго датчика Холла (D4)
#define QUAD_DIR_INVERT    0   // 1 = поменять вперёд/назад местами
#define TEST_TONE_ENABLE   1   // 1 = тон 35 Гц на pin 10 для самотеста
#define LED_PULSE_BLINK    1   // 1 = LED pin 13 мигает в такт импульсам

// Hardware:
int pulsePin =  3;    // Pulse connected to this digital pin (INT1)
int LEDPin   = 13;    // there should be an LED on 13 already

long baud;

// factory defaults
// update these before programming
// if you don't want to use the calibration routines
// the calibration routines can be used to update these without reprogramming
#define DEFAULT_BAUD 4800
#define DEFAULT_KMI_PER_PULSE (1./29470.)   // nautical miles per pulse ()
#define DEFAULT_SPEED_SCALE 1.00            // scale factor for calibration. (multiplies kmi_per_pulse)
#define DEFAULT_A_FILT 1                    // filter pole radians/sec.  time constant = 1/a seconds
#define DEFAULT_DT_PRINT 1                  // s between output strings

// speed calcs
float kmi_per_pulse;         // nautical miles per pulse (now is 1/29470)
float speed_scale;           // scale factor for calibration.  Multiplies kmi_per_pulse
float speed_raw = 0;         // unfiltered speed (signed if quadrature enabled)
float speed_filt = 0;        // low-pass filtered speed (signed)
float a_filt;                // filter pole radians/sec.  time constant = 1/a seconds
float adt = 0;
unsigned long dt_update = 0;
unsigned long last_update_time = 0;

// pulse timing calcs
// volatile so they can be updated in an interrupt
volatile unsigned long dtpulse;
volatile unsigned long edgetime;
volatile unsigned char gotdata = 0;
#if QUADRATURE_ENABLED
volatile signed char quad_dir = 1;   // +1 forward, -1 astern
#endif

// output stuff
float dt_print;                      // s between output strings
float dt_char = 3;                   // ms between output characters ~10/baud*1000
unsigned long print_time = 0;        // [FIX-5] was float
unsigned long char_time  = 0;        // [FIX-5] was float
char nmeastring[50] = "$VWVHW,,T,,M,0.00,N,0.00,K*";
int kt, kttenths, kph, kphtenths;
char checksum = 0xAA;
int ii, jj;

// data is stored here in eeprom
// this is a structure
// ВНИМАНИЕ: раскладку save_t не менять - иначе старые калибровки в EEPROM
// перестанут читаться (checkcode не сойдётся и всё сбросится на дефолты).
struct save_t
{
    unsigned int checkcode;
    long baud;                          // baud rate
    float kmi_per_pulse;                // this should be in eeprom later for calibration
    float speed_scale;                  // scale factor for calibration.
    float a_filt;                       // filter pole radians/sec.  time constant = 1/a seconds
    float dt_print;                     // s between output strings
} saved;

// The setup() method runs once, when the sketch starts
void setup()   {
  // initialize the digital pin as an output:
  pinMode(LEDPin, OUTPUT);
  pinMode(pulsePin, INPUT_PULLUP);
  pinMode(10, OUTPUT);                          // testing pin
#if QUADRATURE_ENABLED
  pinMode(QUAD_PIN, INPUT_PULLUP);              // second Hall sensor
#endif

  // Load data from eeprom
  digitalWrite(LEDPin, HIGH);   // set the LED on
  delay(100);                   // wait for a second
  digitalWrite(LEDPin, LOW);    // set the LED off
  delay(100);                   // wait for a second
  digitalWrite(LEDPin, HIGH);   // set the LED on
  delay(100);                   // wait for a second
  digitalWrite(LEDPin, LOW);    // set the LED off
  delay(500);                   // wait for a second

  EEPROM.get(0, saved);
  baud = saved.baud;
  kmi_per_pulse = saved.kmi_per_pulse;
  speed_scale = saved.speed_scale;
  a_filt = saved.a_filt;
  dt_print = saved.dt_print;

  if (saved.checkcode != 0x1234)
  // handle no eeprom here
  {
      baud = DEFAULT_BAUD;
      kmi_per_pulse = DEFAULT_KMI_PER_PULSE;          // nautical miles per pulse (now 1/29470)
      speed_scale = DEFAULT_SPEED_SCALE;              // scale factor for calibration. (multiplies kmi_per_pulse)
      a_filt = DEFAULT_A_FILT;                        // filter pole radians/sec.  time constant = 1/a seconds
      dt_print = DEFAULT_DT_PRINT;                    // s between output strings
  }
  // Never allow damaged EEPROM values to produce invalid division or baud settings.
  if (baud < 1200 || baud > 115200)
      baud = DEFAULT_BAUD;
  if (!isfinite(kmi_per_pulse) || kmi_per_pulse <= 0.0f || kmi_per_pulse > 0.1f)
      kmi_per_pulse = DEFAULT_KMI_PER_PULSE;
  if (!isfinite(speed_scale) || speed_scale < 0.1f || speed_scale > 20.0f)
      speed_scale = DEFAULT_SPEED_SCALE;
  if (!isfinite(a_filt) || a_filt < 0.1f || a_filt > 10.0f)
      a_filt = DEFAULT_A_FILT;
  if (!isfinite(dt_print) || dt_print < 0.1f || dt_print > 10.0f)
      dt_print = DEFAULT_DT_PRINT;
  dt_char = 20000/(float)baud;                         // ms between output characters; minimum ~10/baud*1000
  Serial.begin(baud);
  Serial.println("\n\r-----------------------------");
  Serial.println("NMEA Water speed sensor");
  Serial.println("       SPEEDLOG++      ");
  Serial.println("-----------------------------\n\r");

  if (saved.checkcode == 0x1234)
  {
    Serial.println("--Loaded Data from EEPROM--");
  }
  else
  {
    Serial.println("--Bad data from EEPROM, resetting--");
  }
  Serial.print("  Baud = ");              // testing
  Serial.println(baud);
  Serial.print("  1/kmi_per_pulse=");     // testing
  Serial.println(1./kmi_per_pulse);
  Serial.print("  speed_scale=");         // testing
  Serial.println(speed_scale);
  Serial.print("  Filter pole = ");       // testing
  Serial.println(a_filt);
  Serial.print("  output interval = ");
  Serial.println(dt_print);
#if QUADRATURE_ENABLED
  Serial.println("  Quadrature dir sensor: ON");
#else
  Serial.println("  Quadrature dir sensor: off");
#endif
  Serial.println("---");

  digitalWrite(LEDPin, HIGH);   // set the LED on
  delay(1000);                  // wait for a second
  digitalWrite(LEDPin, LOW);    // set the LED off
  delay(1000);                  // wait for a second

#if TEST_TONE_ENABLE
  // PWM is configured to make a pulse for testing
  // tone(10,35): kt is Hz*0.1222 with default calibration (29470 pulses/NM),
  // 35 Hz = 4.28 kt. (6.3 kt corresponds to the old 20000 pulses/NM cal.)
  // ВАЖНО: после самотеста снимите перемычку pin10->pin3, иначе тон
  // (push-pull) будет глушить открытый коллектор датчика Холла.
  tone(10, 35);
#endif

  calibration();
  noTone(10);                     // never leave the self-test PWM active after calibration
  edgetime = micros();
  last_update_time = edgetime;
  ii = 0;                       // [FIX-2] индекс вывода NMEA-строки
  attachInterrupt(1, falling_edge, FALLING); // catch falling edge and handle with falling_edge();
}

void calibration(void)
// This routine asks for input
{
  Serial.println("Enter +++ to calibrate");
  print_time = millis();
  ii = 0;
  while ((long)(millis() - print_time) < 5000)
  {
    if (Serial.available() > 0)
    {
      if (Serial.read() == '+')
      {
        ii++;
      } else {
        ii--;
      }
      if (ii < 0) ii = 0;       // [FIX-2] мусор в порту не уводит ii в минус
    }
    if (ii == 3)
    {
      Serial.println("--Calibration---");
      // factory resets:
      Serial.println("\r\n--\r\nFactory Calibration:");
      Serial.println("Press + to start with factory calibration, any other key to skip");
      ii = -1;
      while (ii == -1)
      {
        ii = Serial.read();
      }
      if (ii == '+')
      {
        baud = DEFAULT_BAUD;
        kmi_per_pulse = DEFAULT_KMI_PER_PULSE;        // nautical miles per pulse
        speed_scale = DEFAULT_SPEED_SCALE;            // scale factor for calibration. (multiplies kmi_per_pulse)
        a_filt = DEFAULT_A_FILT;                      // filter pole radians/sec.  time constant = 1/a seconds
        dt_print = DEFAULT_DT_PRINT;                  // s between output strings
      }
      ii = 0;
      Serial.println("\r\n--\r\nPulses per nautical mile:");
      Serial.println("Use + and - keys to change, Enter to accept");
      while (ii != 13)
      {
        float pulses = 1.0f / kmi_per_pulse;
        Serial.print("  ");
        Serial.println(pulses, 0);
        ii = Serial.read();
        if (ii == '+')
        {
          pulses += 100.0f;
          if (pulses > 100000.0f) pulses = 100000.0f;
          kmi_per_pulse = 1.0f / pulses;
        }
        if (ii == '-')
        {
          pulses -= 100.0f;
          if (pulses < 1000.0f) pulses = 1000.0f;
          kmi_per_pulse = 1.0f / pulses;
        }
        if (pulses > 100000.0f)
          kmi_per_pulse = 1.0f / 100000.0f;
      }
      ii = 0;
      Serial.println("\r\n--\r\nSpeed Scale:");
      Serial.println("Use + and - keys to change, Enter to accept");
      while (ii != 13)
      {
        Serial.print("  \r");
        Serial.print(speed_scale);
        ii = Serial.read();
        if (ii == '+')
        {
          speed_scale += 0.01;
        }
        if (ii == '-')
        {
          speed_scale -= 0.01;
        }
        if (speed_scale > 20) speed_scale = 20;
        if (speed_scale < 0.1) speed_scale = 0.1;
      }
      ii = 0;
      Serial.println("\r\n--\r\nFilter Pole (rad/sec):");
      Serial.println("  Time constant = 1/pole (seconds):");
      Serial.println("Use + and - keys to change, Enter to accept");
      while (ii != 13)
      {
        Serial.print("  \r");
        Serial.print(a_filt);
        ii = Serial.read();
        if (ii == '+')
        {
          a_filt += 0.1;
        }
        if (ii == '-')
        {
          a_filt -= 0.1;
        }
        if (a_filt > 10) a_filt = 10;
        if (a_filt < 0.1) a_filt = 0.1;
      }
      ii = 0;
      Serial.println("\r\n--\r\nOutput interval (seconds):");
      Serial.println("Use + and - keys to change, Enter to accept");
      while (ii != 13)
      {
        Serial.print("  \r");
        Serial.print(dt_print);
        ii = Serial.read();
        if (ii == '+')
        {
          dt_print += 0.1;
        }
        if (ii == '-')
        {
          dt_print -= 0.1;
        }
        if (dt_print > 10) dt_print = 10;
        if (dt_print < 0.1) dt_print = 0.1;
      }
      ii = 0;
      Serial.println("\r\n--\r\nBaud Rate: ");
      Serial.println("Use + and - keys to change, Enter to accept");
      while (ii != 13)
      {
        Serial.print("  \r");
        Serial.print(baud);
        ii = Serial.read();
        if (ii == '+')
        {
          baud *= 2;
        }
        if (ii == '-')
        {
          baud /= 2;
        }
        if (baud > 115200) baud = 115200;
        if (baud < 1200) baud = 1200;
      }
      Serial.println("\r\nCycle power or reset to see new baud rate (save first)");
      Serial.println("Press Enter to save, x (or power down now) to abort");
      ii = 0;
      while ((ii != 13) && (ii != 'x'))
      {
        ii = Serial.read();
        if (ii == 13)
        {
          saved.checkcode = 0x1234;
          saved.baud = baud;
          saved.kmi_per_pulse = kmi_per_pulse;      // nautical miles per pulse
          saved.speed_scale = speed_scale;          // scale factor for calibration. (multiplies kmi_per_pulse)
          saved.a_filt = a_filt;                    // filter pole radians/sec.  time constant = 1/a seconds
          saved.dt_print = dt_print;
          EEPROM.put(0, saved);
          Serial.println("Data saved...");
        }
      }
      print_time = 0;  // exit loop sooner
    }
  }
  ii = 0;   // [FIX-2] обязательно сбросить: в loop() ii - индекс NMEA-строки
}

void falling_edge(void)
// what to do on a falling edge
{
  unsigned long t = micros();   // [FIX-3] один вызов micros() вместо двух
  dtpulse = t - edgetime;
  edgetime = t;
#if QUADRATURE_ENABLED
  {
    // [NEW] направление: уровень второго датчика в момент спада первого.
    // Вперёд => второй датчик ещё возбуждён (HIGH), назад => уже нет (LOW).
    signed char d = digitalRead(QUAD_PIN) ? 1 : -1;
#if QUAD_DIR_INVERT
    d = -d;
#endif
    quad_dir = d;
  }
#endif
#if LED_PULSE_BLINK
  PINB = _BV(PB5);              // toggle LED (pin 13 = PB5) в такт вертушке
#endif
  gotdata = 1;
}

// the loop() method runs over and over again,
// as long as the Arduino has power
void loop()
{
  // if it's been too long, fake some 0.001 kt data
  // (знак последнего направления сохраняется: кормой скорость
  //  плавно уйдёт к -0.001, а не прыгнет через ноль)
  if (!gotdata)
  {
    unsigned long elapsed_us = micros() - last_update_time;
    unsigned long threshold_us = (unsigned long)(2.0f * dt_print * 1000000.0f);
    if (elapsed_us >= threshold_us)
    {
      dtpulse = (unsigned long)(kmi_per_pulse/0.001f*3.60e9*speed_scale);
      gotdata = 1;
    }
  }

  // when done timing, do filtering
  // the millis timer overflows after 50 days: unsigned-арифметика
  // ниже wrap-safe, всплесков больше не будет.
  if (gotdata)
  {
    unsigned long dt;
    signed char dir = 1;
    noInterrupts();                       // [FIX-4] атомарно читаем и сбрасываем
    dt = dtpulse;
#if QUADRATURE_ENABLED
    dir = quad_dir;
#endif
    gotdata = 0;                          // [FIX-1] было закомментировано:
                                          // из-за этого скорость "залипала"
                                          // при остановке вертушки
    interrupts();

    if (dt == 0) dt = 1;                  // страховка от деления на нуль
    speed_raw = (float)dir * kmi_per_pulse/(float)dt*3.60e9*speed_scale;   // kt (signed)
    dt_update = (micros() - last_update_time);                             // us
    last_update_time = micros();
    adt = a_filt*(float)dt_update*1.0e-6;
    if (adt < 1.0)
    {
      speed_filt = speed_filt + adt*(speed_raw - speed_filt);              // for stability a*dt < 1
    } else {
      speed_filt = speed_raw;                                              // un-filterable (big dt)
    }

    // make NMEA string
    // [FIX-7] округление, а не отбрасывание; знак - при ходе назад
    {
      float abss = fabsf(speed_filt);
      long hund  = lroundf(abss*100.0f);
      long hundk = lroundf(abss*185.2f);
      const char* sgn = (speed_filt < -0.0049f) ? "-" : "";
      kt        = (int)(hund/100);
      kttenths  = (int)(hund%100);
      kph       = (int)(hundk/100);
      kphtenths = (int)(hundk%100);
      sprintf(nmeastring, "$VWVHW,,T,,M,%s%1d.%02d,N,%s%1d.%02d,K*",
              sgn, kt, kttenths, sgn, kph, kphtenths);
    }
    checksum = 0;
    jj = 1;
    while (nmeastring[jj+1] != 0)
    {
      checksum ^= nmeastring[jj];
      jj++;
    }
  }

  // [FIX-5] wrap-safe сравнения времени вместо float и ">"
  if ((long)(millis() - print_time) >= 0)
  {
    if ((long)(millis() - char_time) >= 0)
    {
      if (nmeastring[ii] == 0)
      { // end of string
        if (checksum < 0x10) Serial.print('0');
        Serial.println(checksum, HEX);
        ii = 0;
        print_time = millis() + (unsigned long)(dt_print*1000.0f);
      } else {
        Serial.print(nmeastring[ii]);
        ii++;
      }
      char_time = millis() + (unsigned long)dt_char;
    }
  }
} // end of loop
