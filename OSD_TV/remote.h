/*
   Код кнопок пульта (DEC)
   Remote Control Button Code (DEC)

   Created in 10.09.2023
   By Karabanov Aleksandr
   https://www.youtube.com/channel/UCkNk5gQMIu8k9xW-uENsBzw

*/

#ifndef REMOTE_H_
#define REMOTE_H_

#include <EEPROM.h>
#include <IRremoteESP8266.h>
#include <IRutils.h>

#define kRecv0 3931267231  // Меню (Menu)
#define kRecv4 3931246831  // Загрузить профиль / Сохранить профиль (Load profile / Save profile)
#define kRecv6 3931283551  // Инфо (Info)
#define kRecv14 3931242751 // Перезагрузка (reboot)
#define kRecv16 3931259071 // Перемещение вправо (moving to the right)
#define kRecv18 3931275391 // Перемещение влево (moving to the left)
#define kRecv20 3931291711 // Перемещение вверх (moving up)
#define kRecv22 3931250911 // Перемещение вниз (moving down)
#define kRecv72 3931283551 // OK
#define kRecv74 3931299871 // Выход (Exit)
#define kRecv1 3931295791  // MUTE_ON
#define kRecv2 3931279471  // + Volume
#define kRecv3 3931263151  // - Volume


const int kRecvPin = 2; // D4, ПИН ИК приемника
IRrecv irrecv(kRecvPin);
decode_results results;
#define EEPROM_SIZE 64
int setIR = 0;

// Структура для хранения ИК-кодов
struct IRCodes {
  uint32_t Menu;
  uint32_t profile;
  uint32_t Info;
  uint32_t reboot;
  uint32_t right;
  uint32_t left;
  uint32_t up;
  uint32_t down;
  uint32_t OK;
  uint32_t Exit;
  uint32_t MUTE;
  uint32_t VolumeUp;
  uint32_t VolumeDown;
};

IRCodes irCodes; // Экземпляр структуры для хранения новых ИК-кодов

const int EEPROM_IRCODES_ADDR = 0; // Адрес в EEPROM, где начинается структура IRCodes

// Функция для чтения кодов из EEPROM
void loadIRCodes() {
  EEPROM.get(EEPROM_IRCODES_ADDR, irCodes);
}

// Функция для записи кодов в EEPROM
void saveIRCodes() {
  EEPROM.put(EEPROM_IRCODES_ADDR, irCodes);
  EEPROM.commit();
}

void OSD_IR_new() {
  if (results.value > 0 && results.value != 0xFFFFFFFF) {

    uint32_t originalValue = results.value; // Сохраняем оригинальное значение для отладки

    // Сравниваем полученный код с кодами, загруженными из EEPROM, и, если нужно, заменяем его
    if (results.value == irCodes.Menu) results.value = kRecv0;
    else if (results.value == irCodes.profile) results.value = kRecv4;
    else if (results.value == irCodes.Info) results.value = kRecv6;
    else if (results.value == irCodes.reboot) results.value = kRecv14;
    else if (results.value == irCodes.right) results.value = kRecv16;
    else if (results.value == irCodes.left) results.value = kRecv18;
    else if (results.value == irCodes.up) results.value = kRecv20;
    else if (results.value == irCodes.down) results.value = kRecv22;
    else if (results.value == irCodes.OK) results.value = kRecv72;
    else if (results.value == irCodes.Exit) results.value = kRecv74;
    else if (results.value == irCodes.MUTE) results.value = kRecv1;
    else if (results.value == irCodes.VolumeUp) results.value = kRecv2;
    else if (results.value == irCodes.VolumeDown) results.value = kRecv3;
	
  }
}

boolean i_Set_OSD_IR_Training = 0;

void OSD_IR_Training() {

  if (irrecv.decode(&results)) {
    if ((uint32_t)results.value != 0xFFFFFFFF) {
      //SerialM.print(F("Code: "));
      i_Set_OSD_IR_Training = 0;
      if (setIR > 0) {
        //SerialM.println((uint32_t)results.value, DEC);
      }
      //SerialM.println(F("--->"));

      if (setIR == 0) {
        i_Set_OSD_IR_Training = 0;
        setIR = 1; // Переходим к обучению "Menu"
        //SerialM.println(F("Started IR learning process"));
        //SerialM.println(" ");
        //SerialM.println(F("Menu"));
        delay(500);
      } else {
        // Обучение конкретной кнопке
        switch (setIR) {
          case 1:
            irCodes.Menu = results.value;
            //SerialM.println(F("Profile"));
            break;
          case 2:
            irCodes.profile = results.value;
            //SerialM.println(F("Info"));
            break;
          case 3:
            irCodes.Info = results.value;
            //SerialM.println(F("Reboot"));
            break;
          case 4:
            irCodes.reboot = results.value;
            //SerialM.println(F("Right"));
            break;
          case 5:
            irCodes.right = results.value;
            //SerialM.println(F("Left"));
            break;
          case 6:
            irCodes.left = results.value;
            //SerialM.println(F("Up"));
            break;
          case 7:
            irCodes.up = results.value;
            //SerialM.println(F("Down"));
            break;
          case 8:
            irCodes.down = results.value;
            //SerialM.println(F("OK"));
            break;
          case 9:
            irCodes.OK = results.value;
            //SerialM.println(F("Mute"));
            break;
          case 10:
            irCodes.MUTE = results.value;
            //SerialM.println(F("Volume +"));
            break;
          case 11:
            irCodes.VolumeUp = results.value;
            //SerialM.println(F("Volume -"));
            break;
          case 12:
            irCodes.VolumeDown = results.value;
            //SerialM.println(F("Exit"));
            break;
          case 13:
            irCodes.Exit = results.value;
            break;
        }
        if (setIR < 13 && results.value != 0xFFFFFFFF ) {
          delay(500);
          setIR++;
        } else if (setIR == 13) {
          setIR = 14;
        }
      }
    }
    irrecv.resume();
    delay(5);
  }
}
#endif