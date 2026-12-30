#include <avr/sleep.h>
#include <avr/power.h>
#include <Wire.h>
#include <TimeLib.h>
#include <avr/wdt.h>
#include <avr/io.h>
#include <avr/pgmspace.h>
#include <avr/interrupt.h>
#include <EEPROM.h> // needed for EEPROM read/write

// ---- I2C audio player ----
// Timer2 generates a 31.25 kHz one-bit pulse-density-modulated output.
// Timer1 remains dedicated to unixTime. Timer2 PWM on its hardware pins is
// consequently unavailable while this audio implementation is installed.
#define AUDIO_SAMPLE_RATE 31250UL
#define AUDIO_MELODY_MAX  32

const int8_t sine256[256] PROGMEM = {
  0, 3, 6, 9, 12, 16, 19, 22, 25, 28, 31, 34, 37, 40, 43, 46,
  49, 51, 54, 57, 60, 63, 65, 68, 71, 73, 76, 78, 81, 83, 85, 88,
  90, 92, 94, 96, 98, 100, 102, 104, 106, 107, 109, 111, 112, 113, 115, 116,
  117, 118, 120, 121, 122, 122, 123, 124, 125, 125, 126, 126, 126, 127, 127, 127,
  127, 127, 127, 127, 126, 126, 126, 125, 125, 124, 123, 122, 122, 121, 120, 118,
  117, 116, 115, 113, 112, 111, 109, 107, 106, 104, 102, 100, 98, 96, 94, 92,
  90, 88, 85, 83, 81, 78, 76, 73, 71, 68, 65, 63, 60, 57, 54, 51,
  49, 46, 43, 40, 37, 34, 31, 28, 25, 22, 19, 16, 12, 9, 6, 3,
  0, -3, -6, -9, -12, -16, -19, -22, -25, -28, -31, -34, -37, -40, -43, -46,
  -49, -51, -54, -57, -60, -63, -65, -68, -71, -73, -76, -78, -81, -83, -85, -88,
  -90, -92, -94, -96, -98, -100, -102, -104, -106, -107, -109, -111, -112, -113, -115, -116,
  -117, -118, -120, -121, -122, -122, -123, -124, -125, -125, -126, -126, -126, -127, -127, -127,
  -127, -127, -127, -127, -126, -126, -126, -125, -125, -124, -123, -122, -122, -121, -120, -118,
  -117, -116, -115, -113, -112, -111, -109, -107, -106, -104, -102, -100, -98, -96, -94, -92,
  -90, -88, -85, -83, -81, -78, -76, -73, -71, -68, -65, -63, -60, -57, -54, -51,
  -49, -46, -43, -40, -37, -34, -31, -28, -25, -22, -19, -16, -12, -9, -6, -3
 };

volatile uint8_t * volatile audioPort = 0;
volatile uint8_t audioMask = 0;
volatile uint32_t audioPhase[3] = {0, 0, 0};
volatile uint32_t audioPhaseIncrement[3] = {0, 0, 0};
volatile uint8_t audioPdmAccumulator = 0;

volatile uint8_t audioRequestedPin = 2;
volatile bool audioPinPending = false;
volatile char audioIncoming[AUDIO_MELODY_MAX + 1];
volatile uint8_t audioIncomingLength = 0;
volatile bool audioStartPending = false;

char audioMelody[AUDIO_MELODY_MAX + 1];
uint8_t audioMelodyPosition = 0;
int8_t audioOctaveOffset = 0;
uint32_t audioNextStepAt = 0;
bool audioStepScheduled = false;
bool audioPlaying = false;



// forward declarations
void serviceAudioPlayer();
void setupAudioTimer();

void setup() {
    Serial.begin(115200);
    setupAudioTimer(); //Timer2 audio sampling; Timer1 remains untouched
}

void loop() {
      volatile char melody[33] = "BBBBBBBCACA";
      int length = 0;
      for (size_t i = 0; i < sizeof(melody); ++i) {
        audioIncoming[i] = melody[i];
        length = i;
        if (melody[i] == '\0') break;
      }
      audioIncoming[10] = '\0';
      audioIncomingLength = length;
      audioStartPending = true;
      delay(2000);
      Serial.print("playing....");
      Serial.println(millis());
}


void setupTimer1(void)
{
    cli();
    TCCR1A = 0;
    TCCR1B = 0;
    OCR1A = 15624;                 // 1 second @ 8 MHz, prescaler 1024
    TCCR1B |= (1 << WGM12);        // CTC mode
    TCCR1B |= (1 << CS12) | (1 << CS10); // prescaler 1024
#if defined(TIMSK1)
    TIMSK1 |= (1 << OCIE1A);       // ATmega328/168/etc
#else
    TIMSK |= (1 << OCIE1A);        // ATmega32 / ATmega32A
#endif
    sei();
}

// Timer2 interrupt: advance three independent phase accumulators, mix the
// sine samples, and emit a one-bit PDM stream on the selected GPIO.
ISR(TIMER2_COMPA_vect) {
  volatile uint8_t *port = audioPort;
  uint8_t mask = audioMask;
  uint32_t inc0 = audioPhaseIncrement[0];
  uint32_t inc1 = audioPhaseIncrement[1];
  uint32_t inc2 = audioPhaseIncrement[2];

  if (port == 0 || (inc0 == 0 && inc1 == 0 && inc2 == 0)) {
    if (port != 0) *port &= (uint8_t)~mask;
    audioPdmAccumulator = 0;
    return;
  }

  audioPhase[0] += inc0;
  audioPhase[1] += inc1;
  audioPhase[2] += inc2;

  int16_t sample = 0;
  if (inc0) sample += (int8_t)pgm_read_byte(&sine256[(uint8_t)(audioPhase[0] >> 24)]);
  if (inc1) sample += (int8_t)pgm_read_byte(&sine256[(uint8_t)(audioPhase[1] >> 24)]);
  if (inc2) sample += (int8_t)pgm_read_byte(&sine256[(uint8_t)(audioPhase[2] >> 24)]);

  // The sum of three signed 8-bit waves is approximately -381..381.
  // Dividing by four keeps the PDM threshold safely inside 0..255.
  uint8_t threshold = (uint8_t)(128 + (sample >> 2));
  uint8_t previous = audioPdmAccumulator;
  audioPdmAccumulator += threshold;
  if (audioPdmAccumulator < previous) {
    *port |= mask;
  } else {
    *port &= (uint8_t)~mask;
  }
}

// Time-domain reference helpers matching the supplied chord-sampling approach.
// The high-rate ISR uses phase accumulators instead, avoiding 64-bit multiply,
// modulo, and division operations 31,250 times per second on an 8-bit AVR.
static uint8_t phase_index(uint32_t frequency_hz, uint32_t time_us) {
  uint64_t product = (uint64_t)frequency_hz * time_us;
  uint32_t fractional_us = product % 1000000ULL;
  return (uint8_t)((fractional_us * 256ULL) / 1000000ULL);
}

int16_t chord_sample(uint32_t f1_hz, uint32_t f2_hz, uint32_t f3_hz,
                     uint32_t time_us) {
  int16_t a = (int8_t)pgm_read_byte(&sine256[phase_index(f1_hz, time_us)]);
  int16_t b = (int8_t)pgm_read_byte(&sine256[phase_index(f2_hz, time_us)]);
  int16_t c = (int8_t)pgm_read_byte(&sine256[phase_index(f3_hz, time_us)]);
  return a + b + c;
}

void setupAudioTimer() {
#if defined(TCCR2A) && defined(TCCR2B) && defined(TIMSK2) && defined(TIMER2_COMPA_vect)
  cli();
  TCCR2A = _BV(WGM21); // CTC mode
  TCCR2B = _BV(CS21);  // prescaler 8
  OCR2A = (uint8_t)((F_CPU / 8UL / AUDIO_SAMPLE_RATE) - 1UL);
  TIMSK2 &= (uint8_t)~_BV(OCIE2A); // enable only while notes are sounding
  sei();
#else
  #error "This audio player requires an AVR with Timer2 CTC support (for example ATmega328P or ATmega644P)."
#endif
}

void setAudioFrequencies(uint32_t f1, uint32_t f2, uint32_t f3) {
  uint32_t frequencies[3] = {f1, f2, f3};
  uint32_t increments[3];
  for (uint8_t i = 0; i < 3; i++) {
    increments[i] = frequencies[i]
      ? (uint32_t)(((uint64_t)frequencies[i] << 32) / AUDIO_SAMPLE_RATE)
      : 0;
  }
  uint8_t oldSREG = SREG;
  cli();
  for (uint8_t i = 0; i < 3; i++) {
    audioPhase[i] = 0;
    audioPhaseIncrement[i] = increments[i];
  }
  audioPdmAccumulator = 0;
  if (audioPort != 0 && (increments[0] || increments[1] || increments[2])) {
    TIMSK2 |= _BV(OCIE2A);
  } else {
    TIMSK2 &= (uint8_t)~_BV(OCIE2A);
    if (audioPort != 0) *audioPort &= (uint8_t)~audioMask;
  }
  SREG = oldSREG;
}

void applyAudioPin(uint8_t pin) {
  if (pin >= NUM_DIGITAL_PINS || pin == SDA || pin == SCL) {
    uint8_t oldSREG = SREG;
    cli();
    audioPort = 0;
    audioMask = 0;
    audioPhaseIncrement[0] = audioPhaseIncrement[1] = audioPhaseIncrement[2] = 0;
    TIMSK2 &= (uint8_t)~_BV(OCIE2A);
    SREG = oldSREG;
    return;
  }
  uint8_t portNumber = digitalPinToPort(pin);
  if (portNumber == NOT_A_PIN) return;

  pinMode(pin, OUTPUT);
  digitalWrite(pin, LOW);
  volatile uint8_t *port = portOutputRegister(portNumber);
  uint8_t mask = digitalPinToBitMask(pin);
  uint8_t oldSREG = SREG;
  cli();
  TIMSK2 &= (uint8_t)~_BV(OCIE2A);
  audioPhaseIncrement[0] = audioPhaseIncrement[1] = audioPhaseIncrement[2] = 0;
  audioPdmAccumulator = 0;
  audioPort = port;
  audioMask = mask;
  SREG = oldSREG;
}

uint32_t audioNoteFrequency(char note, char accidental, int8_t octave) {
  static const uint16_t octave4[12] = {
    262, 277, 294, 311, 330, 349, 370, 392, 415, 440, 466, 494
  };
  int8_t semitone;
  switch (note) {
    case 'C': semitone = 0; break;
    case 'D': semitone = 2; break;
    case 'E': semitone = 4; break;
    case 'F': semitone = 5; break;
    case 'G': semitone = 7; break;
    case 'A': semitone = 9; break;
    case 'B': semitone = 11; break;
    default: return 0;
  }
  if (accidental == '#') semitone++;
  else if (accidental == '-') semitone--;
  if (semitone < 0) { semitone += 12; octave--; }
  if (semitone > 11) { semitone -= 12; octave++; }
  if (octave < 0 || octave > 8) return 0;

  uint32_t frequency = octave4[semitone];
  if (octave < 4) frequency >>= (4 - octave);
  else if (octave > 4) frequency <<= (octave - 4);
  return frequency;
}

bool parseAudioNote(uint32_t &frequency) {
  char note = audioMelody[audioMelodyPosition++];
  if (note >= 'a' && note <= 'g') note -= ('a' - 'A');
  if (note < 'A' || note > 'G') return false;
  char accidental = 0;
  char next = audioMelody[audioMelodyPosition];
  if (next == '#' || next == '-') {
    accidental = next;
    audioMelodyPosition++;
  }
  frequency = audioNoteFrequency(note, accidental, 4 + audioOctaveOffset);
  return true;
}

uint16_t parseAudioDuration() {
  if (audioMelody[audioMelodyPosition] == '1' && audioMelody[audioMelodyPosition + 1] == '6') {
    audioMelodyPosition += 2;
    return 125;
  }
  if (audioMelody[audioMelodyPosition] == '8') {
    audioMelodyPosition++;
    return 250;
  }
  return 500;
}

void serviceAudioPlayer() {
  // Copy I2C callback data atomically, then do all parsing in the main loop.
  if (audioPinPending || audioStartPending) {
    uint8_t oldSREG = SREG;
    cli();
    bool pinPending = audioPinPending;
    uint8_t requestedPin = audioRequestedPin;
    audioPinPending = false;
    bool startPending = audioStartPending;
    uint8_t incomingLength = audioIncomingLength;
    if (startPending) {
      for (uint8_t i = 0; i <= incomingLength; i++) audioMelody[i] = audioIncoming[i];
      audioStartPending = false;
    }
    SREG = oldSREG;

    if (pinPending) applyAudioPin(requestedPin);
    if (startPending) {
      audioMelody[incomingLength] = '\0';
      audioMelodyPosition = 0;
      audioOctaveOffset = 0;
      audioNextStepAt = 0;
      audioStepScheduled = false;
      audioPlaying = incomingLength > 0;
      setAudioFrequencies(0, 0, 0);
    }
  }

  if (!audioPlaying) return;
  uint32_t now = millis();
  if (audioStepScheduled && (int32_t)(now - audioNextStepAt) < 0) return;
  audioStepScheduled = false;

  // Octave directives and whitespace do not consume musical time.
  while (audioMelody[audioMelodyPosition]) {
    char ch = audioMelody[audioMelodyPosition];
    if (ch == ' ' || ch == '\t' || ch == ',' || ch == ';') {
      audioMelodyPosition++;
      continue;
    }
    if (ch == 'O' || ch == 'o') {
      audioMelodyPosition++;
      int8_t sign = 1;
      if (audioMelody[audioMelodyPosition] == '-') {
        sign = -1;
        audioMelodyPosition++;
      } else if (audioMelody[audioMelodyPosition] == '+') {
        audioMelodyPosition++;
      }
      int16_t octave = 0;
      while (audioMelody[audioMelodyPosition] >= '0' && audioMelody[audioMelodyPosition] <= '9') {
        if (octave < 100) octave = octave * 10 + (audioMelody[audioMelodyPosition] - '0');
        audioMelodyPosition++;
      }
      audioOctaveOffset = sign * octave;
      if (audioOctaveOffset < -4) audioOctaveOffset = -4;
      if (audioOctaveOffset > 4) audioOctaveOffset = 4;
      continue;
    }

    uint32_t f1 = 0, f2 = 0, f3 = 0;
    bool rest = false;
    if (ch == 'P' || ch == 'p') {
      audioMelodyPosition++;
      rest = true;
    } else if (ch == '[') {
      audioMelodyPosition++;
      uint8_t noteCount = 0;
      while (audioMelody[audioMelodyPosition] && audioMelody[audioMelodyPosition] != ']') {
        char inside = audioMelody[audioMelodyPosition];
        if (inside == ' ' || inside == ',') {
          audioMelodyPosition++;
          continue;
        }
        uint32_t frequency = 0;
        if (parseAudioNote(frequency)) {
          if (noteCount == 0) f1 = frequency;
          else if (noteCount == 1) f2 = frequency;
          else if (noteCount == 2) f3 = frequency;
          noteCount++;
        }
      }
      if (audioMelody[audioMelodyPosition] == ']') audioMelodyPosition++;
    } else {
      if (!parseAudioNote(f1)) continue;
    }

    uint16_t duration = parseAudioDuration();
    if (rest) setAudioFrequencies(0, 0, 0);
    else setAudioFrequencies(f1, f2, f3);
    audioNextStepAt = now + duration;
    audioStepScheduled = true;
    return;
  }

  audioPlaying = false;
  audioNextStepAt = 0;
  audioStepScheduled = false;
  setAudioFrequencies(0, 0, 0);
}

