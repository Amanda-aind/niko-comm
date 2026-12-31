#pragma once
// Personality layer. It only adjusts motion targets; the original drawing code is untouched.
struct NikoVibe {
  float open, smile, brow, mouth, cheek, ear, squash, gazeY;
  float breathRate, breathAmp, blinkGap, blinkSpeed, lookPace, response, hop;
  PokeMochiMood favourite;
};
//                                 open  smile  brow  mouth cheek  ear squash gazeY  brRate amp  gap  blink look resp hop
static const NikoVibe NIKO_VIBES[] = {
  /* og        */ {1.00f, 0.00f, 0.00f, 0.00f, 0.00f, 0.00f, 0.00f,0.00f, 1.00f,1.1f,1.0f,1.00f,1.0f,1.00f,0.0f, MOOD_CALM},
  /* chill     */ {0.78f, 0.08f, 0.00f,-0.02f, 0.05f,-0.15f, 0.08f,0.05f, 0.70f,1.7f,1.1f,0.65f,1.5f,0.70f,0.0f, MOOD_HAPPY},
  /* energized */ {1.10f, 0.25f, 0.08f, 0.08f, 0.25f, 0.35f,-0.03f,0.00f, 1.90f,1.6f,0.75f,1.25f,0.55f,1.35f,2.5f, MOOD_EXCITED},
  /* grumpy    */ {0.80f,-1.20f,-0.60f,-0.03f,-0.50f,-0.35f, 0.05f,0.00f, 1.00f,0.9f,1.2f,1.00f,1.2f,1.00f,0.0f, MOOD_GRUMPY},
  /* sleepy    */ {0.45f,-0.20f,-0.20f, 0.00f, 0.00f,-0.60f, 0.20f,0.35f, 0.55f,2.4f,0.6f,0.40f,1.9f,0.60f,0.0f, MOOD_SLEEPY},
};
static const char* const NIKO_VIBE_NAMES[] = {"og", "chill", "energized", "grumpy", "sleepy"};
static const uint8_t NIKO_VIBE_COUNT = 5;

static uint8_t nikoVibeId = 1;               // boots as chill
static NikoVibe vibe = NIKO_VIBES[1];        // live values, glide toward the selection

static void nikoVibeStep(float dt) {
  const NikoVibe& t = NIKO_VIBES[nikoVibeId];
  float k = 1.0f - expf(-3.0f * dt);
  vibe.open += (t.open - vibe.open) * k;
  vibe.smile += (t.smile - vibe.smile) * k;
  vibe.brow += (t.brow - vibe.brow) * k;
  vibe.mouth += (t.mouth - vibe.mouth) * k;
  vibe.cheek += (t.cheek - vibe.cheek) * k;
  vibe.ear += (t.ear - vibe.ear) * k;
  vibe.squash += (t.squash - vibe.squash) * k;
  vibe.gazeY += (t.gazeY - vibe.gazeY) * k;
  vibe.breathRate += (t.breathRate - vibe.breathRate) * k;
  vibe.breathAmp += (t.breathAmp - vibe.breathAmp) * k;
  vibe.blinkGap += (t.blinkGap - vibe.blinkGap) * k;
  vibe.blinkSpeed += (t.blinkSpeed - vibe.blinkSpeed) * k;
  vibe.lookPace += (t.lookPace - vibe.lookPace) * k;
  vibe.response += (t.response - vibe.response) * k;
  vibe.hop += (t.hop - vibe.hop) * k;
  vibe.favourite = t.favourite;
}

static void nikoVibeLoad() {
  Preferences p;
  if (p.begin("nikovibe", true)) { nikoVibeId = p.getUChar("id", 1); p.end(); }
  if (nikoVibeId >= NIKO_VIBE_COUNT) nikoVibeId = 1;
  vibe = NIKO_VIBES[nikoVibeId];
}

static bool nikoVibeCommand(const char* name) {
  for (uint8_t i = 0; i < NIKO_VIBE_COUNT; i++) {
    if (strcasecmp(name, NIKO_VIBE_NAMES[i]) != 0) continue;
    nikoVibeId = i;
    Preferences p;
    if (p.begin("nikovibe", false)) { p.putUChar("id", i); p.end(); }
    Serial.printf("[VIBE] %s\n", NIKO_VIBE_NAMES[i]);
    return true;
  }
  Serial.println(F("[VIBE] use: vibe og|chill|energized|grumpy|sleepy"));
  return false;
}
