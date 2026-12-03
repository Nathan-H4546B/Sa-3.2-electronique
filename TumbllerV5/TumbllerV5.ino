





//------------------------------------------------définition des library--------------------------------------------------------//
#include <Arduino.h>
#include "PinChangeInt.h"
#include "Pins.h"
#include "mode.h"
#include "Command.h"
#include "BalanceCar.h"
#include "Ultrasonic.h"
#include "voltage.h"
//-------------------------------------------------------------------------------------------------------------------------------//



unsigned long start_prev_time = 0;
boolean carInitialize_en = true;      // valide l'initialisation de l'initialisation du robot





//___________________________________définition des modes de comportement du robot_________________________________________________//
void functionMode()
{
  switch (function_mode)
  {
  case IDLE:
    break;
  case OBSTACLE:
    obstacleAvoidanceMode();  // mode d'évitement des obstacles
    break;
  case FOLLOW:
    followMode();          // mode de suivi de voiture de tete
    break;
  case BLUETOOTH:          // mode de controle via Bluetooth
    break;
  case FOLLOW2:
    followMode2();        // mode de suivi de voiture suiveuse
    break;
  default:
    break;
  }
}
//____________________________________________________________________________________________________________________________________//




//_______________________________________________________________creation de la fonction définissant les diférentes actions de mouvement du robot_________________________________________________________________________________//
void setMotionState()
{
  switch (motion_mode)//_____________________________________________________activation des différentes actions de mouvement_____________________________________________________//
  {
  case FORWARD:
    switch (function_mode)
    {
    case FOLLOW:
      setting_car_speed = 20;
      setting_turn_speed = 0;
      break;
    case FOLLOW2:
      setting_car_speed = 20;
      setting_turn_speed = 0;
      break;
    case BLUETOOTH:
      setting_car_speed = 80;
      break;
       case IRREMOTE:
      setting_car_speed = 80;
      setting_turn_speed = 0;
      break;
    default:
      setting_car_speed = 40;
      setting_turn_speed = 0;
      break;
    }
    break;
  case BACKWARD:
//______________________________________________________________________________________________________________________________________________________________________________________________________________________________//





  
    switch (function_mode)//____________________________________________________________________________________//
    {
    case FOLLOW:
      setting_car_speed = -20;
      setting_turn_speed = 0;
      break;
    case FOLLOW2:
      setting_car_speed = -20;
      setting_turn_speed = 0;
      break;
    case BLUETOOTH:
      setting_car_speed = -80;
      break;
    case IRREMOTE:
      setting_car_speed = -80;
      setting_turn_speed = 0;
      break;
    default:
      setting_car_speed = -40;
      setting_turn_speed = 0;
      break;
    }
    break;
  case TURNLEFT:
  //__________________________________________________________________________________________________________//

  

 
    switch (function_mode) //__________________________________________________________________________________//
    {
    case FOLLOW:
      setting_car_speed = 0;
      setting_turn_speed = 50;
      break;
    case FOLLOW2:
      setting_car_speed = 0;
      setting_turn_speed = 50;
      break;
    case BLUETOOTH:
      setting_turn_speed = 80;
      break;
       case IRREMOTE:
      setting_car_speed = 0;
      setting_turn_speed = 80;
      break;
    default:
      setting_car_speed = 0;
      setting_turn_speed = 50;
      break;
    }
    break;
  case TURNRIGHT:
//________________________________________________________________________________________________________________//




  
    switch (function_mode)//______________________________________________________________________________________//
    {
    case FOLLOW:
      setting_car_speed = 0;
      setting_turn_speed = -50;
      break;
    case FOLLOW2:
      setting_car_speed = 0;
      setting_turn_speed = -50;
      break;
    case BLUETOOTH:
      setting_turn_speed = -80;
      break;
       case IRREMOTE:
      setting_car_speed = 0;
      setting_turn_speed = -80;
      break;
    default:
      setting_car_speed = 0;
      setting_turn_speed = -50;
      break;
    }
    break;
  case STANDBY://-----------------------------mode roues libres-------------------------------------//
    setting_car_speed = 0;
    setting_turn_speed = 0;
    break;
//---------------------------------------------------------------------------------//




    
  case STOP://--------------------------------------arret de la boucle pricipale du programme----------------------------------------------//
    if (millis() - start_prev_time > 1000)
    {
      function_mode = IDLE;
      if (balance_angle_min <= kalmanfilter_angle && kalmanfilter_angle <= balance_angle_max)
      {
        motion_mode = STANDBY;
      }
    }
    break;//-----------------------------------------------------------------------------------------------------------------------------//



    
  case START://---------------------------------execution au démarage du robot-------------------------------------------------//
    if (millis() - start_prev_time > 2000)
    {
      if (balance_angle_min <= kalmanfilter_angle && kalmanfilter_angle <= balance_angle_max)
      {
        car_speed_integeral = 0;
        setting_car_speed = 0;
        motion_mode = STANDBY;
      }
      else
      {
        motion_mode = STOP;
        carStop();
      }
    }
    break;//------------------------------------------------------------------------------------------------------------------//

    
  default:
    break;
  }
}
//____________________________________________________________________________________________________________________________________________________//




//_________________________________________________________________activation des modes de fonctionnement_____________________________________________________________________//
void keyEventHandle()
{
  if (key_value != '\0')
  {
    key_flag = key_value;

    switch (key_value)
    {
    case 's':
      motion_mode = STANDBY;
      break;
    case 'f':
      motion_mode = FORWARD;
      break;
    case 'b':
      motion_mode = BACKWARD;
      break;
    case 'l':
      motion_mode = TURNLEFT;
      break;
    case 'i':
      motion_mode = TURNRIGHT;
      break;
    case '1':
      function_mode = FOLLOW;
      follow_flag = 0;
      follow_prev_time = millis();
      break;
    case '2':
      function_mode = OBSTACLE;
      obstacle_avoidance_flag = 0;
      obstacle_avoidance_prev_time = millis();
      break;
    case '3':
    rgb_loop:
      key_value = '\0';
      
      break;
    case '4':
      function_mode = IDLE;
      motion_mode = STOP;
      carBack(110);
      delay((kalmanfilter_angle - 30) * (kalmanfilter_angle - 30) / 8);
      carStop();
      start_prev_time = millis();
      //rgb.brightRedColor();
      break;
    case '5':
      if (millis() - start_prev_time > 500 && kalmanfilter_angle >= balance_angle_min)
      {
        start_prev_time = millis();
        motion_mode = START;
      }
      motion_mode = START;
      break;
   
    case '0':
      function_mode = FOLLOW2;
      follow_flag = 0;
      follow_prev_time = millis();
      break;
    case '*':
      break;
    case '#':
      break;
    default:
      break;
    }
    if (key_flag == key_value)
    {
      key_value = '\0';
    }
  }
}
//_____________________________________________________________________________________________________________________//





//______________________________________________mesure et affichage de l'angle_________________________________________//

void getAngle()
{





  
}

//______________________________________________________________________________________________________________________//






//_____________________________________________Set Up_______________________________________________________________//
void setup()
{

  ultrasonicInit();          // appel de la fonction ultrasonicInit dans "ultrasonic.h
//  rgb.initialize();          // initialisation des
//    voltageInit();
  start_prev_time = millis(); // millis est un timer
  carInitialize();            // defini en sortie la PWM et les roues
}
//___________________________________________________________________________________________________________________//


//______________________________________________Boucle principale du programme______________________________________________________________________//
void loop()
{
  getAngle();
  getKeyValue();
  getBluetoothData();         //appel de la fonction permettant les commande par bluetooth
  keyEventHandle();
  getDistance();              //appel de la fonction permettant de detecter les obstacles
  setMotionState();           //appel de la fonction définition des actions de mouvement du robot
  functionMode();             //appel de la fonction 
  checkObstacle();            //appel de la fonction de detection d'obstacle
  
  
  static unsigned long start_time;
  if (millis() - start_time < 10)
  {
    function_mode = IDLE;       // IDLE est une mise en veille légère
    motion_mode = STOP;
    carStop();                  // desactive la PWM et l'alimentation des roues
  }
  if (millis() - start_time == 2000) // Enter the pendulum, the car balances...
  {
    key_value = '5';
  }
}//________________________________________________________________________________________________________________________________________________//
