// Curls: skeleton + IK + mesh deformation + hair springs + face system, drawn by a tiny software renderer.
// Platform independent (no Arduino/ESP headers) so it builds on a desktop for testing.
#pragma once
#include <stdint.h>

namespace pup {

enum Action { A_SWAY, A_LOOK, A_WAVE, A_STRETCH, A_SHRUG, A_HOP, A_CHEER, A_STARTLE, A_SULK, A_TAP, A_THINK, A_DANCE, A_COUNT };
enum Expr { E_NEUTRAL, E_HAPPY, E_JOY, E_GRIN, E_SURPRISED, E_ANGRY, E_SAD, E_SCARED, E_SKEPTICAL, E_SMUG, E_DISGUST, E_SLEEPY, E_MISCHIEF, E_THINKING, E_YAWN, E_COUNT };
constexpr int MICRO_COUNT = 12;

void init(uint32_t seed = 1);
void update(float dt);            // advance animation + IK + hair physics (dt in seconds)
void render(uint16_t* fb);        // draw into a 128x128 RGB565 buffer (native endian)

void play(int action);            // start a move (ignored while another is running unless force)
void setExpr(int expr);
void micro(int index = -1);       // fire a micro-expression (-1 = random)
void shakeHair(float strength = 1, float direction = 1); // spring impulse only; preserves mood/action
void poke();                      // startle reaction (e.g. on shake / tap)
void setAuto(bool on);            // autopilot: random moves and faces
void setMicroAuto(bool on);       // random micro-expressions
void setCameraAuto(bool on);
void setCameraShot(int shot);     // 0 wide, 1 face, 2 hair, 3 hand, 4 foot, 5 mouth, 6 eye, 7 curl
int currentCameraShot();
void setCloseup(bool on);         // camera: false = full body, true = head and shoulders
void setTalking(bool on);         // mouth flap while true
void setEnergy(float e);          // 0.5 .. 1.8 (speed of moves)
void setIntensity(float i);       // 0.3 .. 1.6 (expression strength)
void setBlink(bool on);           // for tests
void setBackground(uint16_t top, uint16_t bottom);

int currentMood(); // 0 relaxed, 1 cheerful, 2 neutral, 3 angry/suspicious
const char* moodName();
int currentAction();              // -1 when idle
int currentExpr();
bool closeup();
bool autopilot();
const char* actionName(int a);
const char* exprName(int e);
// summary colour for an expression, e.g. to tint an RGB LED
void exprColor(int e, uint8_t& r, uint8_t& g, uint8_t& b);

}  // namespace pup
