#define portOfPin(P)\
  (((P)>=0&&(P)<8)?&PORTD:(((P)>7&&(P)<14)?&PORTB:&PORTC))
#define ddrOfPin(P)\
  (((P)>=0&&(P)<8)?&DDRD:(((P)>7&&(P)<14)?&DDRB:&DDRC))
#define pinOfPin(P)\
  (((P)>=0&&(P)<8)?&PIND:(((P)>7&&(P)<14)?&PINB:&PINC))
#define pinIndex(P)((uint8_t)(P>13?P-14:P&7))
#define pinMask(P)((uint8_t)(1<<pinIndex(P)))

#define pinAsInput(P) *(ddrOfPin(P))&=~pinMask(P)
#define pinAsInputPullUp(P) *(ddrOfPin(P))&=~pinMask(P);digitalHigh(P)
#define pinAsOutput(P) *(ddrOfPin(P))|=pinMask(P)
#define digitalLow(P) *(portOfPin(P))&=~pinMask(P)
#define digitalHigh(P) *(portOfPin(P))|=pinMask(P)
#define isHigh(P)((*(pinOfPin(P))& pinMask(P))>0)
#define isLow(P)((*(pinOfPin(P))& pinMask(P))==0)
#define digitalState(P)((uint8_t)isHigh(P))
#ifndef QTRSensors_h
#define QTRSensors_h

#define QTR_EMITTERS_OFF              0
#define QTR_EMITTERS_ON               1
#define QTR_EMITTERS_ON_AND_OFF       2
#define QTR_EMITTERS_ODD_EVEN         3
#define QTR_EMITTERS_ODD_EVEN_AND_OFF 4
#define QTR_EMITTERS_MANUAL           5

#define QTR_NO_EMITTER_PIN  255

#define QTR_BANK_ODD  1
#define QTR_BANK_EVEN 2

#define QTR_MAX_SENSORS 31

class QTRSensors
{
  public:

    virtual void read(unsigned int *sensor_values, unsigned char readMode = QTR_EMITTERS_ON);

    virtual void emittersOff();
    virtual void emittersOn();

    void calibrate(unsigned char readMode = QTR_EMITTERS_ON);

    void resetCalibration();

    void readCalibrated(unsigned int *sensor_values, unsigned char readMode = QTR_EMITTERS_ON);

    int readLine(unsigned int *sensor_values, unsigned char readMode = QTR_EMITTERS_ON, unsigned char white_line = 0);

    unsigned int *calibratedMinimumOn;
    unsigned int *calibratedMaximumOn;
    unsigned int *calibratedMinimumOff;
    unsigned int *calibratedMaximumOff;

    ~QTRSensors();

  protected:

    QTRSensors();

    virtual void init(unsigned char *pins, unsigned char numSensors, unsigned char emitterPin);

    virtual void readPrivate(unsigned int *sensor_values, unsigned char step = 1, unsigned char start = 0) = 0;

    unsigned char *_pins;
    unsigned char _numSensors;
    unsigned char _emitterPin;
    unsigned int _maxValue;

  private:

    void calibrateOnOrOff(unsigned int **calibratedMinimum,
                          unsigned int **calibratedMaximum,
                          unsigned char readMode);

    int _lastValue;
};

class QTRDimmable : virtual public QTRSensors
{
  public:

    void read(unsigned int *sensor_values, unsigned char readMode = QTR_EMITTERS_ON) override;

    void emittersOff() override;

    void emittersOff(unsigned char bank, bool wait = true);

    void emittersOn() override;

    void emittersOn(unsigned char bank, bool wait = true);

    void emitterBankSelect(unsigned char bank);

    void setDimmingLevel(unsigned char dimmingLevel);
    unsigned char getDimmingLevel() {
      return _dimmingLevel;
    }

  protected:

    QTRDimmable() {}

    void init(unsigned char *pins, unsigned char numSensors,
              unsigned char emitterPin) override;
    void init(unsigned char *pins, unsigned char numSensors,
              unsigned char oddEmitterPin, unsigned char evenEmitterPin);

  private:

    unsigned char _evenEmitterPin;
    unsigned char _dimmingLevel;
};

class QTRSensorsRC : virtual public QTRSensors
{
  public:

    QTRSensorsRC() {}

    QTRSensorsRC(unsigned char* pins, unsigned char numSensors,
                 unsigned int timeout = 2500, unsigned char emitterPin = QTR_NO_EMITTER_PIN);

    virtual void init(unsigned char* pins, unsigned char numSensors,
                      unsigned int timeout = 2500, unsigned char emitterPin = QTR_NO_EMITTER_PIN);

  private:

    void readPrivate(unsigned int *sensor_values, unsigned char step = 1, unsigned char start = 0) override;
};

class QTRSensorsAnalog : virtual public QTRSensors
{
  public:

    QTRSensorsAnalog() {}

    QTRSensorsAnalog(unsigned char* analogPins,
                     unsigned char numSensors, unsigned char numSamplesPerSensor = 4,
                     unsigned char emitterPin = QTR_NO_EMITTER_PIN);

    virtual void init(unsigned char* analogPins, unsigned char numSensors,
                      unsigned char numSamplesPerSensor = 4, unsigned char emitterPin = QTR_NO_EMITTER_PIN);

  protected:

    unsigned char _numSamplesPerSensor;

  private:

    void readPrivate(unsigned int *sensor_values, unsigned char step = 1, unsigned char start = 0) override;
};

class QTRDimmableRC: public QTRDimmable, public QTRSensorsRC
{
  public:

    QTRDimmableRC() {}

    QTRDimmableRC(unsigned char* pins,
                  unsigned char numSensors, unsigned int timeout = 2500,
                  unsigned char emitterPin = QTR_NO_EMITTER_PIN);

    QTRDimmableRC(unsigned char* pins,
                  unsigned char numSensors, unsigned int timeout,
                  unsigned char oddEmitterPin, unsigned char evenEmitterPin);

    void init(unsigned char* pins, unsigned char numSensors,
              unsigned int timeout = 2500, unsigned char emitterPin = QTR_NO_EMITTER_PIN) override;
    void init(unsigned char* pins,
              unsigned char numSensors, unsigned int timeout,
              unsigned char oddEmitterPin, unsigned char evenEmitterPin);
};

class QTRDimmableAnalog: public QTRDimmable, public QTRSensorsAnalog
{
  public:

    QTRDimmableAnalog() {}

    QTRDimmableAnalog(unsigned char* analogPins,
                      unsigned char numSensors, unsigned char numSamplesPerSensor = 4,
                      unsigned char emitterPin = QTR_NO_EMITTER_PIN);

    QTRDimmableAnalog(unsigned char* analogPins,
                      unsigned char numSensors, unsigned char numSamplesPerSensor,
                      unsigned char oddEmitterPin, unsigned char evenEmitterPin);

    void init(unsigned char* analogPins, unsigned char numSensors,
              unsigned char numSamplesPerSensor = 4, unsigned char emitterPin = QTR_NO_EMITTER_PIN) override;
    void init(unsigned char* analogPins,
              unsigned char numSensors, unsigned char numSamplesPerSensor,
              unsigned char oddEmitterPin, unsigned char evenEmitterPin);
};

#endif
#include <stdlib.h>

#include <Arduino.h>

QTRSensors::QTRSensors() :
  calibratedMinimumOn(nullptr),
  calibratedMaximumOn(nullptr),
  calibratedMinimumOff(nullptr),
  calibratedMaximumOff(nullptr),
  _pins(nullptr)
{

}

void QTRSensors::init(unsigned char *pins, unsigned char numSensors,
                      unsigned char emitterPin)
{
  calibratedMinimumOn = nullptr;
  calibratedMaximumOn = nullptr;
  calibratedMinimumOff = nullptr;
  calibratedMaximumOff = nullptr;

  _lastValue = 0;

  if (numSensors > QTR_MAX_SENSORS)
    _numSensors = QTR_MAX_SENSORS;
  else
    _numSensors = numSensors;

  if (_pins == nullptr)
  {
    _pins = (unsigned char*)malloc(sizeof(unsigned char) * _numSensors);
    if (_pins == nullptr)
      return;
  }

  unsigned char i;
  for (i = 0; i < _numSensors; i++)
  {
    _pins[i] = pins[i];
  }

  _emitterPin = emitterPin;
}

void QTRSensors::read(unsigned int *sensor_values, unsigned char readMode)
{
  unsigned char i;

  if (readMode == QTR_EMITTERS_ON || readMode == QTR_EMITTERS_ON_AND_OFF)
    emittersOn();
  else if (readMode == QTR_EMITTERS_OFF)
    emittersOff();

  readPrivate(sensor_values);

  if (readMode != QTR_EMITTERS_MANUAL)
    emittersOff();

  if (readMode == QTR_EMITTERS_ON_AND_OFF)
  {
    unsigned int off_values[QTR_MAX_SENSORS];
    readPrivate(off_values);

    for (i = 0; i < _numSensors; i++)
    {
      sensor_values[i] += _maxValue - off_values[i];
    }
  }
}

void QTRSensors::emittersOff()
{
  if (_emitterPin == QTR_NO_EMITTER_PIN)
    return;
  pinMode(_emitterPin, OUTPUT);
  digitalWrite(_emitterPin, LOW);
  delayMicroseconds(200);
}

void QTRSensors::emittersOn()
{
  if (_emitterPin == QTR_NO_EMITTER_PIN)
    return;
  pinMode(_emitterPin, OUTPUT);
  digitalWrite(_emitterPin, HIGH);
  delayMicroseconds(200);
}

void QTRSensors::resetCalibration()
{
  unsigned char i;
  for (i = 0; i < _numSensors; i++)
  {
    if (calibratedMinimumOn)
      calibratedMinimumOn[i] = _maxValue;
    if (calibratedMinimumOff)
      calibratedMinimumOff[i] = _maxValue;
    if (calibratedMaximumOn)
      calibratedMaximumOn[i] = 0;
    if (calibratedMaximumOff)
      calibratedMaximumOff[i] = 0;
  }
}

void QTRSensors::calibrate(unsigned char readMode)
{
  if (readMode == QTR_EMITTERS_ON_AND_OFF || readMode == QTR_EMITTERS_ON)
  {
    calibrateOnOrOff(&calibratedMinimumOn,
                     &calibratedMaximumOn,
                     QTR_EMITTERS_ON);
  }

  if (readMode == QTR_EMITTERS_ON_AND_OFF || readMode == QTR_EMITTERS_OFF)
  {
    calibrateOnOrOff(&calibratedMinimumOff,
                     &calibratedMaximumOff,
                     QTR_EMITTERS_OFF);
  }
}

void QTRSensors::calibrateOnOrOff(unsigned int **calibratedMinimum,
                                  unsigned int **calibratedMaximum,
                                  unsigned char readMode)
{
  int i;
  unsigned int sensor_values[16];
  unsigned int max_sensor_values[16];
  unsigned int min_sensor_values[16];

  if (*calibratedMaximum == 0)
  {
    *calibratedMaximum = (unsigned int*)malloc(sizeof(unsigned int) * _numSensors);

    if (*calibratedMaximum == 0)
      return;

    for (i = 0; i < _numSensors; i++)
      (*calibratedMaximum)[i] = 0;
  }
  if (*calibratedMinimum == 0)
  {
    *calibratedMinimum = (unsigned int*)malloc(sizeof(unsigned int) * _numSensors);

    if (*calibratedMinimum == 0)
      return;

    for (i = 0; i < _numSensors; i++)
      (*calibratedMinimum)[i] = _maxValue;
  }

  int j;
  for (j = 0; j < 10; j++)
  {
    read(sensor_values, readMode);
    for (i = 0; i < _numSensors; i++)
    {

      if (j == 0 || max_sensor_values[i] < sensor_values[i])
        max_sensor_values[i] = sensor_values[i];

      if (j == 0 || min_sensor_values[i] > sensor_values[i])
        min_sensor_values[i] = sensor_values[i];
    }
  }

  for (i = 0; i < _numSensors; i++)
  {
    if (min_sensor_values[i] > (*calibratedMaximum)[i])
      (*calibratedMaximum)[i] = min_sensor_values[i];
    if (max_sensor_values[i] < (*calibratedMinimum)[i])
      (*calibratedMinimum)[i] = max_sensor_values[i];
  }
}

void QTRSensors::readCalibrated(unsigned int *sensor_values, unsigned char readMode)
{
  int i;

  if (readMode == QTR_EMITTERS_ON_AND_OFF || readMode == QTR_EMITTERS_OFF)
    if (!calibratedMinimumOff || !calibratedMaximumOff)
      return;
  if (readMode == QTR_EMITTERS_ON_AND_OFF || readMode == QTR_EMITTERS_ON)
    if (!calibratedMinimumOn || !calibratedMaximumOn)
      return;

  read(sensor_values, readMode);

  for (i = 0; i < _numSensors; i++)
  {
    unsigned int calmin, calmax;
    unsigned int denominator;

    if (readMode == QTR_EMITTERS_ON)
    {
      calmax = calibratedMaximumOn[i];
      calmin = calibratedMinimumOn[i];
    }
    else if (readMode == QTR_EMITTERS_OFF)
    {
      calmax = calibratedMaximumOff[i];
      calmin = calibratedMinimumOff[i];
    }
    else
    {

      if (calibratedMinimumOff[i] < calibratedMinimumOn[i])
        calmin = _maxValue;
      else
        calmin = calibratedMinimumOn[i] + _maxValue - calibratedMinimumOff[i];

      if (calibratedMaximumOff[i] < calibratedMaximumOn[i])
        calmax = _maxValue;
      else
        calmax = calibratedMaximumOn[i] + _maxValue - calibratedMaximumOff[i];
    }

    denominator = calmax - calmin;

    signed int x = 0;
    if (denominator != 0)
      x = (((signed long)sensor_values[i]) - calmin)
          * 1000 / denominator;
    if (x < 0)
      x = 0;
    else if (x > 1000)
      x = 1000;
    sensor_values[i] = x;
  }

}

int QTRSensors::readLine(unsigned int *sensor_values,
                         unsigned char readMode, unsigned char white_line)
{
  unsigned char i, on_line = 0;
  unsigned long avg;

  unsigned int sum;

  readCalibrated(sensor_values, readMode);

  avg = 0;
  sum = 0;

  for (i = 0; i < _numSensors; i++) {
    int value = sensor_values[i];
    if (white_line)
      value = 1000 - value;

    if (value > 200) {
      on_line = 1;
    }

    if (value > 50) {
      avg += (long)(value) * (i * 1000);
      sum += value;
    }
  }

  if (!on_line)
  {

    if (_lastValue < (_numSensors - 1) * 1000 / 2)
      return 0;

    else
      return (_numSensors - 1) * 1000;

  }

  _lastValue = avg / sum;

  return _lastValue;
}

void QTRDimmable::init(unsigned char *pins, unsigned char numSensors,
                       unsigned char emitterPin)
{
  QTRSensors::init(pins, numSensors, emitterPin);
  _evenEmitterPin = QTR_NO_EMITTER_PIN;
}

void QTRDimmable::init(unsigned char *pins, unsigned char numSensors,
                       unsigned char oddEmitterPin, unsigned char evenEmitterPin)
{
  QTRSensors::init(pins, numSensors, oddEmitterPin);
  _evenEmitterPin = evenEmitterPin;
}

void QTRDimmable::read(unsigned int *sensor_values, unsigned char readMode)
{
  if (readMode == QTR_EMITTERS_ODD_EVEN || readMode == QTR_EMITTERS_ODD_EVEN_AND_OFF)
  {
    emitterBankSelect(QTR_BANK_ODD);

    readPrivate(sensor_values, 2, 0);

    emitterBankSelect(QTR_BANK_EVEN);

    readPrivate(sensor_values, 2, 1);
  }
  else
  {
    if (readMode == QTR_EMITTERS_ON || readMode == QTR_EMITTERS_ON_AND_OFF)
      emittersOn();
    else if (readMode == QTR_EMITTERS_OFF)
      emittersOff();

    readPrivate(sensor_values);
  }
  if (readMode != QTR_EMITTERS_MANUAL)
    emittersOff();

  if (readMode == QTR_EMITTERS_ON_AND_OFF || readMode == QTR_EMITTERS_ODD_EVEN_AND_OFF)
  {
    unsigned char i;

    unsigned int off_values[QTR_MAX_SENSORS];
    readPrivate(off_values);

    for (i = 0; i < _numSensors; i++)
    {
      sensor_values[i] += _maxValue - off_values[i];
    }
  }
}

void QTRDimmable::emittersOff()
{
  if (_evenEmitterPin != QTR_NO_EMITTER_PIN)
  {

    pinMode (_evenEmitterPin, INPUT);
  }
  emittersOff(QTR_BANK_ODD);
}

void QTRDimmable::emittersOff(unsigned char bank, bool wait)
{
  unsigned char ePin;

  if (bank == QTR_BANK_ODD)
  {
    ePin = _emitterPin;
  }
  else
  {
    ePin = _evenEmitterPin;
  }

  if (ePin == QTR_NO_EMITTER_PIN)
    return;

  pinMode(ePin, OUTPUT);
  digitalWrite(ePin, LOW);

  if (wait)
  {

    delayMicroseconds(1200);
  }
}

void QTRDimmable::emittersOn()
{
  if (_evenEmitterPin != QTR_NO_EMITTER_PIN)
  {

    pinMode (_evenEmitterPin, INPUT);
  }
  emittersOn(QTR_BANK_ODD);
}

void QTRDimmable::emittersOn(unsigned char bank, bool wait)
{
  unsigned char ePin;

  if (bank == QTR_BANK_ODD)
  {
    ePin = _emitterPin;
  }
  else
  {
    ePin = _evenEmitterPin;
  }

  if (ePin == QTR_NO_EMITTER_PIN)
    return;

  pinMode(ePin, OUTPUT);
  digitalWrite(ePin, HIGH);
  unsigned int turnOnStart = micros();

  noInterrupts();
  for (unsigned char i = 0; i < _dimmingLevel; i++)
  {
    delayMicroseconds(1);
    digitalWrite(ePin, LOW);
    delayMicroseconds(1);
    digitalWrite(ePin, HIGH);
  }
  interrupts();

  if (wait)
  {

    while ((unsigned int)(micros() - turnOnStart) < 300)
    {
      delayMicroseconds(10);
    }
  }
}

void QTRDimmable::emitterBankSelect(unsigned char bank)
{
  unsigned char offBank;

  if (bank == QTR_BANK_ODD)
  {
    offBank = QTR_BANK_EVEN;
  }
  else
  {
    offBank = QTR_BANK_ODD;
  }

  emittersOff(offBank, false);
  unsigned int turnOffStart = micros();

  emittersOn(bank);

  while ((unsigned int)(micros() - turnOffStart) < 1200)
  {
    delayMicroseconds(10);
  }
}

void QTRDimmable::setDimmingLevel(unsigned char dimmingLevel)
{
  if (dimmingLevel > 31)
  {
    dimmingLevel = 31;
  }
  _dimmingLevel = dimmingLevel;
}

QTRSensorsRC::QTRSensorsRC(unsigned char* pins,
                           unsigned char numSensors, unsigned int timeout, unsigned char emitterPin)
{
  init(pins, numSensors, timeout, emitterPin);
}

void QTRSensorsRC::init(unsigned char* pins,
                        unsigned char numSensors, unsigned int timeout, unsigned char emitterPin)
{
  QTRSensors::init(pins, numSensors, emitterPin);

  _maxValue = timeout;
}

void QTRSensorsRC::readPrivate(unsigned int *sensor_values, unsigned char step, unsigned char start)
{
  unsigned char i;

  if (_pins == 0)
    return;

  for (i = start; i < _numSensors; i += step)
  {
    sensor_values[i] = _maxValue;
    pinAsOutput(_pins[i]);
    digitalHigh(_pins[i]);
  }

  delayMicroseconds(10);

  for (i = start; i < _numSensors; i += step)
  {
    pinAsInput(_pins[i]);
    digitalLow(_pins[i]);
  }

  unsigned long startTime = micros();
  while (micros() - startTime < _maxValue)
  {
    unsigned int time = micros() - startTime;
    for (i = start; i < _numSensors; i += step)
    {
      if (isLow(_pins[i]) && time < sensor_values[i])
        sensor_values[i] = time;
    }
  }
}

QTRSensorsAnalog::QTRSensorsAnalog(unsigned char* analogPins,
                                   unsigned char numSensors, unsigned char numSamplesPerSensor,
                                   unsigned char emitterPin)
{
  init(analogPins, numSensors, numSamplesPerSensor, emitterPin);
}

void QTRSensorsAnalog::init(unsigned char* analogPins,
                            unsigned char numSensors, unsigned char numSamplesPerSensor,
                            unsigned char emitterPin)
{
  QTRSensors::init(analogPins, numSensors, emitterPin);

  _numSamplesPerSensor = numSamplesPerSensor;
  _maxValue = 1023;
}

void QTRSensorsAnalog::readPrivate(unsigned int *sensor_values, unsigned char step, unsigned char start)
{
  unsigned char i, j;

  if (_pins == 0)
    return;

  for (i = start; i < _numSensors; i += step)
    sensor_values[i] = 0;

  for (j = 0; j < _numSamplesPerSensor; j++)
  {
    for (i = start; i < _numSensors; i += step)
    {
      sensor_values[i] += analogRead(_pins[i]);
    }
  }

  for (i = start; i < _numSensors; i += step)
    sensor_values[i] = (sensor_values[i] + (_numSamplesPerSensor >> 1)) /
                       _numSamplesPerSensor;
}

QTRDimmableRC::QTRDimmableRC(unsigned char* pins,
                             unsigned char numSensors, unsigned int timeout,
                             unsigned char emitterPin)
{
  init(pins, numSensors, timeout, emitterPin);
}

QTRDimmableRC::QTRDimmableRC(unsigned char* pins,
                             unsigned char numSensors, unsigned int timeout,
                             unsigned char oddEmitterPin, unsigned char evenEmitterPin)
{
  init(pins, numSensors, timeout, oddEmitterPin, evenEmitterPin);
}

void QTRDimmableRC::init(unsigned char* pins,
                         unsigned char numSensors, unsigned int timeout, unsigned char emitterPin)
{
  QTRDimmable::init(pins, numSensors, emitterPin);

  _maxValue = timeout;
}

void QTRDimmableRC::init(unsigned char* pins,
                         unsigned char numSensors, unsigned int timeout,
                         unsigned char oddEmitterPin, unsigned char evenEmitterPin)
{
  QTRDimmable::init(pins, numSensors, oddEmitterPin, evenEmitterPin);

  _maxValue = timeout;
}

QTRDimmableAnalog::QTRDimmableAnalog(unsigned char* analogPins,
                                     unsigned char numSensors, unsigned char numSamplesPerSensor,
                                     unsigned char emitterPin)
{
  init(analogPins, numSensors, numSamplesPerSensor, emitterPin);
}

QTRDimmableAnalog::QTRDimmableAnalog(unsigned char* analogPins,
                                     unsigned char numSensors, unsigned char numSamplesPerSensor,
                                     unsigned char oddEmitterPin, unsigned char evenEmitterPin)
{
  init(analogPins, numSensors, numSamplesPerSensor, oddEmitterPin, evenEmitterPin);
}

void QTRDimmableAnalog::init(unsigned char* analogPins,
                             unsigned char numSensors, unsigned char numSamplesPerSensor,
                             unsigned char emitterPin)
{
  QTRDimmable::init(analogPins, numSensors, emitterPin);

  _numSamplesPerSensor = numSamplesPerSensor;
  _maxValue = 1023;
}

void QTRDimmableAnalog::init(unsigned char* analogPins,
                             unsigned char numSensors, unsigned char numSamplesPerSensor,
                             unsigned char oddEmitterPin, unsigned char evenEmitterPin)
{
  QTRDimmable::init(analogPins, numSensors, oddEmitterPin, evenEmitterPin);

  _numSamplesPerSensor = numSamplesPerSensor;
  _maxValue = 1023;
}

QTRSensors::~QTRSensors()
{
  if (_pins)
    free(_pins);
  if (calibratedMaximumOn)
    free(calibratedMaximumOn);
  if (calibratedMaximumOff)
    free(calibratedMaximumOff);
  if (calibratedMinimumOn)
    free(calibratedMinimumOn);
  if (calibratedMinimumOff)
    free(calibratedMinimumOff);
}

#define Kp 0.1
#define Kd 2
#define Ki .01
#define MaxSpeed 255
#define BaseSpeed 255
#define NUM_SENSORS  7
#define TIMEOUT       2500
#define EMITTER_PIN   QTR_NO_EMITTER_PIN
#define speedturn 255
#define rightMotor1 A4
#define rightMotor2 A3
#define rightMotorPWM 9
#define leftMotor1 A0
#define leftMotor2 A1
#define leftMotorPWM 10
#define motorPower A2
#define threshold 700
#define led 13
int drivePastDelay = 100;
QTRSensorsRC qtrrc((unsigned char[]) {
  8,7,6,5,4,3,2
}, NUM_SENSORS, TIMEOUT, EMITTER_PIN);
unsigned int sensorValues[NUM_SENSORS];
unsigned int line_position = 0;
char path[100] = "";
unsigned char dir;
unsigned char path_length = 0;

void setup()
{
  pinAsOutput(rightMotor1);
  pinAsOutput(rightMotor2);
  pinAsOutput(rightMotorPWM);
  pinAsOutput(leftMotor1);
  pinAsOutput(leftMotor2);
  pinAsOutput(leftMotorPWM);
  pinAsOutput(motorPower);
  pinAsOutput(led);
  digitalHigh(motorPower);

  delay(3000);
  Serial.begin(9600);

  for (int i = 0; i <= 200; i++)
  {

    digitalLow( rightMotor1 );
    digitalHigh( rightMotor2 );
    digitalLow( leftMotor1 );
    digitalHigh( leftMotor2 );
    analogWrite(rightMotorPWM, 255);
    analogWrite(leftMotorPWM, 255);
    qtrrc.calibrate();

  }

  analogWrite(rightMotorPWM, 0);
  analogWrite(leftMotorPWM, 0);
  delay(3000);

}

void loop()
{

  MazeSolve();

}

void follow_line()
{
      digitalLow( rightMotor2 );
      digitalHigh( rightMotor1 );
      digitalLow( leftMotor1 );
      digitalHigh( leftMotor2 );
  int lastError = 0;

  while (1)
  {

    line_position = qtrrc.readLine(sensorValues);

    int error = line_position - 3000;
    int error1 = error - lastError;
    int error2 = (2.0 / 3.0) * error2 + error ;
    int motorSpeed = Kp * error + Kd * error1 + Ki * error2;
    int rightMotorSpeed = BaseSpeed - motorSpeed;
    int leftMotorSpeed = BaseSpeed + motorSpeed;
    if (rightMotorSpeed > MaxSpeed ) rightMotorSpeed = MaxSpeed;
    if (leftMotorSpeed > MaxSpeed ) leftMotorSpeed = MaxSpeed;
    if (rightMotorSpeed < 0)rightMotorSpeed = 0;
    if (leftMotorSpeed < 0)leftMotorSpeed = 0;
    analogWrite(rightMotorPWM, rightMotorSpeed);
    analogWrite(leftMotorPWM, leftMotorSpeed);

    lastError = error;

    qtrrc.readLine(sensorValues);
    if (sensorValues[0] > threshold || sensorValues[6] > threshold)
    {
      analogWrite(rightMotorPWM, 255);
      analogWrite(leftMotorPWM, 255);
      return;
    }
    if (sensorValues[0] < threshold && sensorValues[1] < threshold && sensorValues[2] < threshold && sensorValues[3] < threshold && sensorValues[4] < threshold && sensorValues[5] < threshold && sensorValues[6] < threshold )
    {

      analogWrite(rightMotorPWM, 255);
      analogWrite(leftMotorPWM, 255);
      return;
    }

}

}
void turn(char dir)
{
  switch (dir)
  { case 'L':
      digitalLow( rightMotor2 );
      digitalHigh( rightMotor1 );
      digitalLow( leftMotor2 );
      digitalHigh( leftMotor1 );
      analogWrite(rightMotorPWM, speedturn);
      analogWrite(leftMotorPWM, speedturn);
      line_position = qtrrc.readLine(sensorValues);

      while (sensorValues[0] < threshold)
      {
        line_position = qtrrc.readLine(sensorValues);
      }

      line_position = qtrrc.readLine(sensorValues);

      while (sensorValues[2] < threshold || sensorValues[3] < threshold)
      {
        line_position = qtrrc.readLine(sensorValues);
      }

      digitalLow( leftMotor1 );
      digitalHigh( leftMotor2 );
      digitalHigh( rightMotor2 );
      digitalHigh( rightMotor1 );
      analogWrite(rightMotorPWM, 255);
      break;

    case 'R':
      digitalLow( rightMotor1 );
      digitalHigh( rightMotor2 );
      digitalLow( leftMotor1 );
      digitalHigh( leftMotor2 );
      analogWrite(rightMotorPWM, speedturn);
      analogWrite(leftMotorPWM, speedturn);
      line_position = qtrrc.readLine(sensorValues);

      while (sensorValues[6] < threshold)
      {
        line_position = qtrrc.readLine(sensorValues);
      }
      line_position = qtrrc.readLine(sensorValues);

      while (sensorValues[4] < threshold || sensorValues[3] < threshold)
      {
        line_position = qtrrc.readLine(sensorValues);
      }

      digitalLow( rightMotor1 );
      digitalHigh( rightMotor2 );
      digitalLow( leftMotor1 );
      digitalHigh( leftMotor2 );
      analogWrite(leftMotorPWM, 255);
      break;

    case 'B':
     digitalLow( rightMotor1 );
      digitalHigh( rightMotor2 );
      digitalLow( leftMotor1 );
      digitalHigh( leftMotor2 );
      analogWrite(rightMotorPWM, speedturn);
      analogWrite(leftMotorPWM, speedturn);
      line_position = qtrrc.readLine(sensorValues);

      while (sensorValues[6] < threshold)
      {
        line_position = qtrrc.readLine(sensorValues);
      }
      line_position = qtrrc.readLine(sensorValues);

      while (sensorValues[4] < threshold || sensorValues[3] < threshold)
      {
        line_position = qtrrc.readLine(sensorValues);
      }

      digitalLow( rightMotor1 );
      digitalHigh( rightMotor2 );
      digitalLow( leftMotor1 );
      digitalHigh( leftMotor2 );
      analogWrite(leftMotorPWM, 255);
      break;

    case 'S':

      break;
  }
}

char select_turn(unsigned char found_left, unsigned char found_straight, unsigned char found_right)
{

  if (found_left)
    return 'L';
  else if (found_straight)
    return 'S';
  else if (found_right)
    return 'R';
  else
    return 'B';
}

void simplify_path()
{

  if (path_length < 3 || path[path_length - 2] != 'B')
    return;

  int total_angle = 0;
  int i;
  for (i = 1; i <= 3; i++)
  {
    switch (path[path_length - i])
    {
      case 'R':
        total_angle += 90;
        break;
      case 'L':
        total_angle += 270;
        break;
      case 'B':
        total_angle += 180;
        break;
    }
  }

  total_angle = total_angle % 360;

  switch (total_angle)
  {
    case 0:
      path[path_length - 3] = 'S';
      break;
    case 90:
      path[path_length - 3] = 'R';
      break;
    case 180:
      path[path_length - 3] = 'B';
      break;
    case 270:
      path[path_length - 3] = 'L';
      break;
  }
  path_length -= 2;
}

void MazeSolve()
{
  while (1)
  { follow_line();
    unsigned char found_left = 0;
    unsigned char found_straight = 0;
    unsigned char found_right = 0;
qtrrc.readLine(sensorValues);

    if (sensorValues[0] > threshold)
      found_left = 1;
else if (sensorValues[6] > threshold)
    {

      for (int i = 0; i < 100; i++)
      {
        qtrrc.readLine(sensorValues);
        if (sensorValues[0] > threshold)
        {
           found_left = 1;
           delay(310);
           goto bailout;
         }
      }

      found_right = 1;
    }

    if ( found_left == 1)
    {

      delay(320);
    }

bailout:
    qtrrc.readLine(sensorValues);
    if (sensorValues[3] > threshold || sensorValues[4] > threshold|| sensorValues[2] > threshold)
      found_straight = 1;

qtrrc.readLine(sensorValues);
    if( sensorValues[0] > threshold && sensorValues[1] > threshold && sensorValues[2] > threshold && sensorValues[3] > threshold && sensorValues[4] > threshold && sensorValues[5] > threshold && sensorValues[6] > threshold )
break;
    unsigned char dir = select_turn(found_left, found_straight, found_right);

    turn(dir);

    path[path_length] = dir;
    path_length ++;

    simplify_path();
  }

  while (1)
  {

    analogWrite(rightMotorPWM, 0);
    analogWrite(leftMotorPWM, 0);
    for (int i = 0; i < 10; i++)
{digitalLow( led );
delay(200);
        digitalHigh( led );
        delay(200);
}

    for (int i = 0; i < path_length; i++)
    {

      follow_line();
      if (path[i] == 'S')
      {
        delay(130);
      }
      else if (path[i] == 'R')
      {
        delay(120);
      }
      else {

        delay(120);
      }

      turn(path[i]);
    }

    follow_line();

  }

}
