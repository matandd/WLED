#include "wled.h"
/*
 * This v1 usermod file allows you to add own functionality to WLED more easily
 * See: https://github.com/wled-dev/WLED/wiki/Add-own-functionality
 * EEPROM bytes 2750+ are reserved for your custom use case. (if you extend #define EEPSIZE in const.h)
 * If you just need 8 bytes, use 2551-2559 (you do not need to increase EEPSIZE)
 *
 * Consider the v2 usermod API if you need a more advanced feature set!
 */

//Use userVar0 and userVar1 (API calls &U0=,&U1=, uint16_t)

//gets called once at boot. Do all initialization that doesn't depend on network here
// Butterfly pendant: TPS22917 LED rail on GPIO4, T5848 1.8 V LDO on GPIO5.
// A static constructor runs before setup() so the LED rail is up before beginStrip().
#ifndef PENDANT_LED_EN
#define PENDANT_LED_EN 4
#endif
#ifndef PENDANT_MIC_EN
#define PENDANT_MIC_EN 5
#endif
static void pendantEnableRails()
{
  pinMode(PENDANT_LED_EN, OUTPUT);
  digitalWrite(PENDANT_LED_EN, HIGH);
  pinMode(PENDANT_MIC_EN, OUTPUT);
  digitalWrite(PENDANT_MIC_EN, HIGH);
}
struct PendantRails {
  PendantRails() { pendantEnableRails(); }
};
static PendantRails s_pendantRails;

void userSetup()
{
  pendantEnableRails();
}

//gets called every time WiFi is (re-)connected. Initialize own network interfaces here
void userConnected()
{

}

//loop. You can use "if (WLED_CONNECTED)" to check for successful connection
void userLoop()
{

}
