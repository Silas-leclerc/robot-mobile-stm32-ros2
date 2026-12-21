#include "main.h"
#include "motorCommand.h"
#include "quadEncoder.h"
#include "captDistIR.h"
#include "VL53L0X.h"
#include "groveLCD.h"

#include <string.h>
#include <stdlib.h>

#define ARRAY_LEN 100
#define SAMPLING_PERIOD_ms 5
#define FIND_MOTOR_INIT_POS 0

// ################################################
#define EX1 1
#define EX2 2
#define EX3 3

#define SYNCHRO_EX EX3
// ################################################
// ################################################
//  PARAMETRE A MODIFIER EN FONCTION DU N° ROBOT
#define ROS_DOMAIN_ID 1 // On a le robot numéro 8
// ################################################
extern UART_HandleTypeDef huart1;
extern UART_HandleTypeDef huart2;
extern DMA_HandleTypeDef hdma_usart1_rx;
extern DMA_HandleTypeDef hdma_usart1_tx;
extern DMA_HandleTypeDef hdma_usart2_rx;
extern DMA_HandleTypeDef hdma_usart2_tx;

extern I2C_HandleTypeDef hi2c1;

/* Definitions for defaultTask */
osThreadId_t defaultTaskHandle;
const osThreadAttr_t defaultTask_attributes = {
    .name = "defaultTask",
    .stack_size = 3000 * 4,
    .priority = (osPriority_t)osPriorityNormal,
};

// Déclaration des objets synchronisants !! Ne pas oublier de les créer
xSemaphoreHandle xSemaphore = NULL;
xQueueHandle QMD = NULL;
xQueueHandle QMG = NULL;
xQueueHandle QLCD = NULL;

/* mutex pour protéger 'commande' */
SemaphoreHandle_t cmd_mutex = NULL;

struct AMessage // Exemple de type de message pour queues, on peut mettre ce qu'on veut
{
  char command;
  int consigne;
};

/* variable globale qui contiendra la commande reçue */
rosidl_runtime_c__String commande;
rosidl_runtime_c__String bary;
rosidl_runtime_c__String surface;
rosidl_runtime_c__String vitesse_consigne;
void SystemClock_Config(void);
void microros_task(void *argument);
uint16_t mes_vl53 = 0;
uint16_t dist_back_vl53 = 0;
uint16_t capteur_IR_gauche = 0;
uint16_t capteur_IR_droit = 0;

int Left_first_index_reached = 0;
int Right_first_index_reached = 0;

// Déclaration globale pour tous les modes (EX1, EX2, EX3)
typedef enum
{
  MODE_STOP = 0,
  MODE_MANUEL = 1,
  MODE_ALEATOIRE = 2,
  MODE_TRACKING = 3,
  MODE_MANUEL_FRONT = 4,
  MODE_MANUEL_BACK = 5,
  MODE_MANUEL_LEFT = 6,
  MODE_MANUEL_RIGHT = 7
} RobotMode;

volatile RobotMode current_mode = MODE_STOP;
volatile int consigne_left = 0;
volatile int consigne_right = 0;
volatile int vitesse_max = 500; // Vitesse max par défaut

// Variables pour publier les vitesses réelles
volatile int16_t speed_left_actual = 0;
volatile int16_t speed_right_actual = 0;

//========================================================================
#if SYNCHRO_EX == EX1

// Variables du PI
#define Te 5
#define tau 40
#define Ti (0.1 * tau)
#define Ki (Te / Ti)
#define Kp 0.01
int tab_speed[100];
int tab_cde[100];

// Paramètres pour le mode aléatoire (IR Sharp GP2D12: 100–800 mm)
// ATTENTION: 'tab_dist' est en ADC brut (12 bits). Ajustez ce seuil après calibration.
#define SPEED_FORWARD_RPM 1200
#define SPEED_TURN_FAST_RPM 1200
#define SPEED_TURN_SLOW_RPM 600

static void task_A(void *pvParameters)
{
  int speed = 0;
  int err;
  static float ui = 0.0;
  float up;
  static int i = 0;

  for (;;)
  {
    speed = quadEncoder_GetSpeedL();
    // erreur
    err = 1000 - speed;
    up = Kp * (float)err;
    ui = ui + Kp * Ki * (float)err;
    motorLeft_SetDuty(100 + up + ui);

    // Impression temporaire pour debug sur GTKterm
/*    printf("[MG] consigne=1500, speed=%d, err=%d, cmd=%.2f\r\n", speed, err, 100+up+ui);*/

    if (i < 100)
    {
      tab_speed[i] = speed;
      tab_cde[i] = up + ui;
      i++;
    }

    vTaskDelay(5);
  }
}

static void task_B(void *pvParameters)
{
  int speed = 0;
  int err;
  static float ui = 0.0;
  float up;
  static int i = 0;

  for (;;)
  {
    speed = quadEncoder_GetSpeedR();
    // erreur
    err = 1500 - speed;
    up = Kp * (float)err;
    ui = ui + Kp * Ki * (float)err;
    motorRight_SetDuty(100 + up + ui);

    // Impression temporaire pour debug sur GTKterm
    //printf("[MD] consigne=1000, speed=%d, err=%d, cmd=%.2f\r\n", speed, err, 100+up+ui);

    if (i < 100)
    {
      tab_speed[i] = speed;
      tab_cde[i] = up + ui;
      i++;
    }

    vTaskDelay(5);
  }
}
//========================================================
#elif SYNCHRO_EX == EX2
// Variables du PI
#define Te 5
#define tau 40
#define Ti (0.1 * tau)
#define Ki (Te / Ti)
#define Kp 0.01
int tab_speed[100];
int tab_cde[100];

int speedL = 0;
int errL;
static float uiL = 0.0;
float upL;
static int iL = 0;

static void task_C(void *pvParameters)
{

  for (;;)
  {

    xSemaphoreTake(xSemaphore, portMAX_DELAY);
    speedL = quadEncoder_GetSpeedL();
    // erreur
    errL = 1000 - speedL;
    upL = Kp * (float)errL;
    uiL = uiL + Kp * Ki * (float)errL;
    motorLeft_SetDuty(100 + upL + uiL);

    // if (i<100){
    //	tab_speed[i]= speed;
    //	tab_cde[i]= up+ui;
    // i++;
    //}

    printf("Moteur GAUCHE \n\r");
    xSemaphoreGive(xSemaphore);
  }
}

int speedR = 0;
int errR;
static float uiR = 0.0;
float upR;
static int iR = 0;

static void task_D(void *pvParameters)
{

  for (;;)
  {
    xSemaphoreTake(xSemaphore, portMAX_DELAY);
    speedR = quadEncoder_GetSpeedR();
    // erreur
    errR = 1000 - speedR;
    upR = Kp * (float)errR;
    uiR = uiR + Kp * Ki * (float)errR;
    motorRight_SetDuty(100 + upR + uiR);

    // if (i<100){
    //	tab_speed[i]= speed;
    //	tab_cde[i]= up+ui;
    // i++;
    //}

    printf("Moteur DROIT \n\r");
    xSemaphoreGive(xSemaphore);
  }
}

//========================================================
#elif SYNCHRO_EX == EX3
#define Te 5
#define tau 40
#define Ti (0.1 * tau)
#define Ki (Te / Ti)
#define Kp 0.01
int tab_speed[100];
int tab_cde[100];

static void task_Dec(void *pvParameters)
{
  struct AMessage pxMessageL, pxMessageR;
  int tab_dist[2];

  vTaskDelay(1000);

  for (;;)
  {
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_4, 1);


    // Lecture des capteurs de distance
    captDistIR_Get(tab_dist);                                  // Capteurs IR avant
    dist_back_vl53 = VL53L0X_readRangeContinuousMillimeters(); // Capteur laser arrière

    // Mettre à jour les variables globales pour publication
    capteur_IR_gauche = tab_dist[0];
    capteur_IR_droit = tab_dist[1];

    switch (current_mode)
    {

    case MODE_STOP:
      pxMessageL.consigne = 0;
      pxMessageR.consigne = 0;
      break;

    case MODE_MANUEL:
      // Mode manuel au repos : prêt, mais à l'arrêt tant qu'aucune flèche n'est pressée
      pxMessageL.consigne = 0;
      pxMessageR.consigne = 0;
      break;

    case MODE_MANUEL_FRONT:
      // Détection d'obstacle devant (IR) : on bloque l'avance par sécurité
      if (tab_dist[0] > 2000 || tab_dist[1] > 2000)
      {
        pxMessageL.consigne = 0;
        pxMessageR.consigne = 0;
      }
      else
      {
        pxMessageL.consigne = vitesse_max;
        pxMessageR.consigne = vitesse_max;
      }
      break;

    case MODE_MANUEL_BACK:
      // Détection d'obstacle derrière (laser VL53) : on bloque le recul par sécurité
      if (dist_back_vl53 < 200)
      {
        pxMessageL.consigne = 0;
        pxMessageR.consigne = 0;
      }
      else
      {
        pxMessageL.consigne = -vitesse_max;
        pxMessageR.consigne = -vitesse_max;
      }
      break;

    case MODE_MANUEL_LEFT:
      pxMessageL.consigne = -vitesse_max;
      pxMessageR.consigne = vitesse_max;
      break;
    case MODE_MANUEL_RIGHT:
      pxMessageL.consigne = vitesse_max;
      pxMessageR.consigne = -vitesse_max;
      break;

    case MODE_ALEATOIRE:
    {

      int distL = tab_dist[0];
      int distR = tab_dist[1];

      if (distL > 2000 || distR > 2000)
      {
        if (distL > distR) // Tourner à droite
        {
          pxMessageL.consigne = vitesse_max;
          pxMessageR.consigne = -vitesse_max;
        }
        else // tourner à gauche
        {
          pxMessageL.consigne = -vitesse_max;
          pxMessageR.consigne = vitesse_max;
        }
      }
      else if (dist_back_vl53 < 200) // aller tout droit avec acceleration
      {
        pxMessageL.consigne = vitesse_max * 1.2;
        pxMessageR.consigne = vitesse_max * 1.2;
      }

      else // aller tout droit
      {
        pxMessageL.consigne = vitesse_max;
        pxMessageR.consigne = vitesse_max;
      }
    }
    break;

    case MODE_TRACKING:
    {
      // Mode tracking basé sur barycentre et surface
      int bary_x = atoi(bary.data);  // Convertir string en int
      int surf = atoi(surface.data); // Convertir string en int

      // Analyse de la surface pour avancer/reculer
      if (surf > 400)
      {
        // Surface trop grande -> reculer
        pxMessageL.consigne = -300;
        pxMessageR.consigne = -300;
      }
      else if (surf > 200)
      {
        // Surface OK -> ajuster direction selon barycentre
        if (bary_x < 220)
        {
          // Objet trop à gauche -> tourner à droite
          pxMessageL.consigne = -200;
          pxMessageR.consigne = 200;
        }
        else if (bary_x >= 220 && bary_x <= 420)
        {
          // Objet centré -> aller tout droit
          pxMessageL.consigne = 200;
          pxMessageR.consigne = 200;
        }
        else
        {
          // Objet trop à droite -> tourner à gauche
          pxMessageL.consigne = 200;
          pxMessageR.consigne = -200;
        }
      }
      else if (surf > 0)
      {
        // Surface OK -> ajuster direction selon barycentre
        if (bary_x < 220)
        {
          // Objet trop à gauche -> tourner à droite
          pxMessageL.consigne = -500;
          pxMessageR.consigne = 500;
        }
        else if (bary_x >= 220 && bary_x <= 420)
        {
          // Objet centré -> aller tout droit
          pxMessageL.consigne = 500;
          pxMessageR.consigne = 500;
        }
        else
        {
          // Objet trop à droite -> tourner à gauche
          pxMessageL.consigne = 500;
          pxMessageR.consigne = -500;
        }
      }
      else
      {
        // Objet non trouvé -> s'arreter
        pxMessageL.consigne = 0;
        pxMessageR.consigne = 0;
      }
    }
    break;

    default:
      pxMessageL.consigne = 0;
      pxMessageR.consigne = 0;
      break;
    }

    xQueueSend(QMG, (void *)&pxMessageL, portMAX_DELAY);
    xSemaphoreTake(xSemaphore, portMAX_DELAY);
    xQueueSend(QMD, (void *)&pxMessageR, portMAX_DELAY);
    xSemaphoreTake(xSemaphore, portMAX_DELAY);

    // Envoyer le mode actuel à la tâche LCD
    struct AMessage lcd_msg;
    lcd_msg.command = 'M'; // 'M' pour Mode
    lcd_msg.consigne = (int)current_mode;
    xQueueSend(QLCD, (void *)&lcd_msg, 0); // Non bloquant
   // printf("TACHE DEC \n\r");
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_4, 0);
    vTaskDelay(SAMPLING_PERIOD_ms);
  }
}

static void task_MG(void *pvParameters)
{
  struct AMessage pxRxedMessageMG;
  int consigne = 0;
  int speedL = 0;
  int errL;
  static float uiL = 0.0;
  float upL;
  static int iL = 0;

  for (;;)
  {
    xQueueReceive(QMG, &(pxRxedMessageMG), portMAX_DELAY);
    consigne = pxRxedMessageMG.consigne;
    // printf("TASK MG \r\n");
    speedL = quadEncoder_GetSpeedL();

    // Mettre à jour la vitesse réelle pour publication ROS
    speed_left_actual = speedL;

    if (consigne == 0)
    {
      // Arrêt franc : on vide l'intégrateur (anti-windup) et on force le duty neutre
      uiL = 0.0f;
      motorLeft_SetDuty(100);
    }
    else
    {
      // erreur
      errL = consigne - speedL;
      upL = Kp * (float)errL;
      uiL = uiL + Kp * Ki * (float)errL;
      motorLeft_SetDuty(100 + upL + uiL);
    }

    xSemaphoreGive(xSemaphore);
  }
}

static void task_MD(void *pvParameters)
{
  struct AMessage pxRxedMessageMD;
  int consigne = 0;

  int speedR = 0;
  int errR;
  static float uiR = 0.0;
  float upR;
  static int iR = 0;

  for (;;)
  {
    xQueueReceive(QMD, &(pxRxedMessageMD), portMAX_DELAY);
    consigne = pxRxedMessageMD.consigne;
    // printf("TASK MD \r\n");
    speedR = quadEncoder_GetSpeedR();

    // Mettre à jour la vitesse réelle pour publication ROS
    speed_right_actual = speedR;

    if (consigne == 0)
    {
      // Arrêt franc : on vide l'intégrateur (anti-windup) et on force le duty neutre
      uiR = 0.0f;
      motorRight_SetDuty(100);
    }
    else
    {
      // erreur
      errR = consigne - speedR;
      upR = Kp * (float)errR;
      uiR = uiR + Kp * Ki * (float)errR;
      motorRight_SetDuty(100 + upR + uiR);
    }

    xSemaphoreGive(xSemaphore);
  }
}

static void task_LCD(void *pvParameters)
{
  struct AMessage pxRxedMessageLCD;
  static RobotMode last_displayed_mode = (RobotMode)-1; // Mode précédent affiché

  const char *mode_names[] = {
      "STOP",         // MODE_STOP = 0
      "MANUEL",       // MODE_MANUEL = 1
      "ALEATOIRE",    // MODE_ALEATOIRE = 2
      "TRACKING",     // MODE_TRACKING = 3
      "MANUEL_FRONT", // MODE_MANUEL_FRONT = 4
      "MANUEL_BACK",  // MODE_MANUEL_BACK = 5
      "MANUEL_LEFT",  // MODE_MANUEL_LEFT = 6
      "MANUEL_RIGHT"  // MODE_MANUEL_RIGHT = 7
  };

  for (;;)
  {
    // Attendre un message de changement de mode (non bloquant avec timeout)
    if (xQueueReceive(QLCD, &(pxRxedMessageLCD), 100) == pdTRUE)
    {
      // Un nouveau mode a été reçu, vérifier s'il a changé
      RobotMode new_mode = (RobotMode)pxRxedMessageLCD.consigne;

      if (new_mode != last_displayed_mode)
      {
        // Le mode a changé, mettre à jour l'écran
        last_displayed_mode = new_mode;

        groveLCD_clear();
        groveLCD_setCursor(0, 0);
        groveLCD_term_printf("Mode:");
        groveLCD_setCursor(0, 1);

        // Afficher le nom du mode actuel
        if (new_mode >= 0 && new_mode <= 7)
        {
          groveLCD_term_printf("%s", mode_names[new_mode]);
        }
        else
        {
          groveLCD_term_printf("UNKNOWN");
        }
      }
    }
    // Pas besoin de vTaskDelay ici car xQueueReceive avec timeout gère déjà l'attente
  }
  {
    groveLCD_term_printf("UNKNOWN");
  }

  vTaskDelay(1000); // Délai pour éviter les refresh trop fréquents
}

#endif

//=========================================================================
// prototypes de transport / allocs (déjà présents dans ton code)
bool cubemx_transport_open(struct uxrCustomTransport *transport);
bool cubemx_transport_close(struct uxrCustomTransport *transport);
size_t cubemx_transport_write(struct uxrCustomTransport *transport, const uint8_t *buf, size_t len, uint8_t *err);
size_t cubemx_transport_read(struct uxrCustomTransport *transport, uint8_t *buf, size_t len, int timeout, uint8_t *err);

void *microros_allocate(size_t size, void *state);
void microros_deallocate(void *pointer, void *state);
void *microros_reallocate(void *pointer, size_t size, void *state);
void *microros_zero_allocate(size_t number_of_elements, size_t size_of_element, void *state);

/* Callback pour la commande */
void subscription_callback(const void *msgin)
{
  const std_msgs__msg__String *msg = (const std_msgs__msg__String *)msgin;

  xSemaphoreTake(cmd_mutex, portMAX_DELAY);
  size_t len = msg->data.size;
  memcpy(commande.data, msg->data.data, len);
  commande.data[len] = '\0';
  commande.size = len;

  /* Interprétation des commandes - changement de mode */
  if (strcmp(commande.data, "MODE_STOP") == 0)
  {
    current_mode = MODE_STOP;
    printf("Mode: STOP\n\r");
  }
  else if (strcmp(commande.data, "MODE_MANUEL") == 0)
  {
    current_mode = MODE_MANUEL;
    printf("Mode: MANUEL\n\r");
  }
  else if (strcmp(commande.data, "MODE_ALEATOIRE") == 0)
  {
    current_mode = MODE_ALEATOIRE;
    printf("Mode: ALEATOIRE\n\r");
  }
  else if (strcmp(commande.data, "MODE_TRACKING") == 0)
  {
    current_mode = MODE_TRACKING;
    printf("Mode: TRACKING\n\r");
  }
  else if (strcmp(commande.data, "MODE_MANUEL_FRONT") == 0)
  {
    current_mode = MODE_MANUEL_FRONT;
    printf("Mode: MANUEL_FRONT\n\r");
  }
  else if (strcmp(commande.data, "MODE_MANUEL_BACK") == 0)
  {
    current_mode = MODE_MANUEL_BACK;
    printf("Mode: MANUEL_BACK\n\r");
  }
  else if (strcmp(commande.data, "MODE_MANUEL_LEFT") == 0)
  {
    current_mode = MODE_MANUEL_LEFT;
    printf("Mode: MANUEL_LEFT\n\r");
  }
  else if (strcmp(commande.data, "MODE_MANUEL_RIGHT") == 0)
  {
    current_mode = MODE_MANUEL_RIGHT;
    printf("Mode: MANUEL_RIGHT\n\r");
  }
  else
  {
    printf("Commande inconnue: %s\n\r", commande.data);
  }

  xSemaphoreGive(cmd_mutex);
}

/* Callback pour le barycentre */
void bary_callback(const void *msgin)
{
  const std_msgs__msg__String *msg = (const std_msgs__msg__String *)msgin;

  xSemaphoreTake(cmd_mutex, portMAX_DELAY);
  size_t len = msg->data.size;
  memcpy(bary.data, msg->data.data, len);
  bary.data[len] = '\0';
  bary.size = len;

  printf("Barycentre X recu: %s\n\r", bary.data);

  xSemaphoreGive(cmd_mutex);
}

/* Callback pour la surface */
void surface_callback(const void *msgin)
{
  const std_msgs__msg__String *msg = (const std_msgs__msg__String *)msgin;

  xSemaphoreTake(cmd_mutex, portMAX_DELAY);
  size_t len = msg->data.size;
  memcpy(surface.data, msg->data.data, len);
  surface.data[len] = '\0';
  surface.size = len;

  printf("Surface recu: %s\n\r", surface.data);

  xSemaphoreGive(cmd_mutex);
}

/* Callback pour la consigne de vitesse */
void vitesse_callback(const void *msgin)
{
  const std_msgs__msg__String *msg = (const std_msgs__msg__String *)msgin;

  xSemaphoreTake(cmd_mutex, portMAX_DELAY);
  size_t len = msg->data.size;
  memcpy(vitesse_consigne.data, msg->data.data, len);
  vitesse_consigne.data[len] = '\0';
  vitesse_consigne.size = len;

  // Convertir en int et mettre à jour la vitesse max
  vitesse_max = atoi(vitesse_consigne.data);

  printf("Vitesse consigne recu: %s (vitesse_max = %d)\n\r", vitesse_consigne.data, vitesse_max);

  xSemaphoreGive(cmd_mutex);
}

void microros_task(void *argument)
{
  rmw_uros_set_custom_transport(true, (void *)&huart1, cubemx_transport_open, cubemx_transport_close, cubemx_transport_write, cubemx_transport_read);

  rcl_allocator_t freeRTOS_allocator = rcutils_get_zero_initialized_allocator();
  freeRTOS_allocator.allocate = microros_allocate;
  freeRTOS_allocator.deallocate = microros_deallocate;
  freeRTOS_allocator.reallocate = microros_reallocate;
  freeRTOS_allocator.zero_allocate = microros_zero_allocate;

  if (!rcutils_set_default_allocator(&freeRTOS_allocator))
  {
    printf("Error on default allocators (line %d)\n", __LINE__);
  }

  // micro-ROS app
  rclc_support_t support;
  rcl_allocator_t allocator;
  allocator = rcl_get_default_allocator();

  // create node
  rcl_node_t node;
  rcl_node_options_t node_ops = rcl_node_get_default_options();
  rcl_init_options_t init_options = rcl_get_zero_initialized_init_options();
  rcl_init_options_init(&init_options, allocator);
  rcl_init_options_set_domain_id(&init_options, ROS_DOMAIN_ID);

  rclc_support_init_with_options(&support, 0, NULL, &init_options, &allocator);
  rclc_node_init_default(&node, "STM32_Node", "", &support);

  // create publishers
  rcl_publisher_t publisher_dist_back;
  std_msgs__msg__String sensor_dist_back_msg;
  rclc_publisher_init_default(&publisher_dist_back, &node, ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, String), "/sensor/dist_back");

  rcl_publisher_t publisher_IR_gauche;
  std_msgs__msg__String sensor_IR_gauche_msg;
  rclc_publisher_init_default(&publisher_IR_gauche, &node, ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, String), "/sensor/IR_gauche");

  rcl_publisher_t publisher_IR_droit;
  std_msgs__msg__String sensor_IR_droit_msg;
  rclc_publisher_init_default(&publisher_IR_droit, &node, ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, String), "/sensor/IR_droit");

  // Publishers pour les vitesses et consignes des moteurs
  rcl_publisher_t publisher_speed_left;
  std_msgs__msg__String motor_speed_left_msg;
  rclc_publisher_init_default(&publisher_speed_left, &node, ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, String), "/motor/speed_left");

  rcl_publisher_t publisher_speed_right;
  std_msgs__msg__String motor_speed_right_msg;
  rclc_publisher_init_default(&publisher_speed_right, &node, ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, String), "/motor/speed_right");

  // create subscribers
  rcl_subscription_t subscriber;
  std_msgs__msg__String str_msg;
  rclc_subscription_init_default(&subscriber, &node, ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, String), "/command/move");

  rcl_subscription_t subscriber_bary;
  std_msgs__msg__String bary_msg;
  rclc_subscription_init_default(&subscriber_bary, &node, ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, String), "/camera/bary_x");

  rcl_subscription_t subscriber_surface;
  std_msgs__msg__String surface_msg;
  rclc_subscription_init_default(&subscriber_surface, &node, ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, String), "/camera/surface");

  rcl_subscription_t subscriber_vitesse;
  std_msgs__msg__String vitesse_msg;
  rclc_subscription_init_default(&subscriber_vitesse, &node, ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, String), "/command/vitesse");

  // Add subscriptions to the executor
  rclc_executor_t executor;
  rclc_executor_init(&executor, &support.context, 4, &allocator); // ! 'NUMBER OF HANDLES' A MODIFIER EN FONCTION DU NOMBRE DE TOPICS
  rclc_executor_add_subscription(&executor, &subscriber, &str_msg, &subscription_callback, ON_NEW_DATA);
  rclc_executor_add_subscription(&executor, &subscriber_bary, &bary_msg, &bary_callback, ON_NEW_DATA);
  rclc_executor_add_subscription(&executor, &subscriber_surface, &surface_msg, &surface_callback, ON_NEW_DATA);
  rclc_executor_add_subscription(&executor, &subscriber_vitesse, &vitesse_msg, &vitesse_callback, ON_NEW_DATA);

  str_msg.data.data = (char *)malloc(ARRAY_LEN * sizeof(char));
  str_msg.data.size = 0;
  str_msg.data.capacity = ARRAY_LEN;

  bary_msg.data.data = (char *)malloc(ARRAY_LEN * sizeof(char));
  bary_msg.data.size = 0;
  bary_msg.data.capacity = ARRAY_LEN;

  surface_msg.data.data = (char *)malloc(ARRAY_LEN * sizeof(char));
  surface_msg.data.size = 0;
  surface_msg.data.capacity = ARRAY_LEN;

  vitesse_msg.data.data = (char *)malloc(ARRAY_LEN * sizeof(char));
  vitesse_msg.data.size = 0;
  vitesse_msg.data.capacity = ARRAY_LEN;

  sensor_dist_back_msg.data.data = (char *)malloc(ARRAY_LEN * sizeof(char));
  sensor_dist_back_msg.data.size = 0;
  sensor_dist_back_msg.data.capacity = ARRAY_LEN;

  sensor_IR_gauche_msg.data.data = (char *)malloc(ARRAY_LEN * sizeof(char));
  sensor_IR_gauche_msg.data.size = 0;
  sensor_IR_gauche_msg.data.capacity = ARRAY_LEN;

  sensor_IR_droit_msg.data.data = (char *)malloc(ARRAY_LEN * sizeof(char));
  sensor_IR_droit_msg.data.size = 0;
  sensor_IR_droit_msg.data.capacity = ARRAY_LEN;

  motor_speed_left_msg.data.data = (char *)malloc(ARRAY_LEN * sizeof(char));
  motor_speed_left_msg.data.size = 0;
  motor_speed_left_msg.data.capacity = ARRAY_LEN;

  motor_speed_right_msg.data.data = (char *)malloc(ARRAY_LEN * sizeof(char));
  motor_speed_right_msg.data.size = 0;
  motor_speed_right_msg.data.capacity = ARRAY_LEN;

  /* ---- Initialisation de la variable globale 'commande' ---- */
  commande.data = (char *)malloc(ARRAY_LEN * sizeof(char));
  if (commande.data != NULL)
  {
    commande.size = 0;
    commande.capacity = ARRAY_LEN;
    commande.data[0] = '\0';
  }
  else
  {
    commande.size = 0;
    commande.capacity = 0;
    printf("Erreur malloc commande\n\r");
  }

  /* ---- Initialisation de la variable globale 'bary' ---- */
  bary.data = (char *)malloc(ARRAY_LEN * sizeof(char));
  if (bary.data != NULL)
  {
    bary.size = 0;
    bary.capacity = ARRAY_LEN;
    bary.data[0] = '\0';
  }
  else
  {
    bary.size = 0;
    bary.capacity = 0;
    printf("Erreur malloc bary\n\r");
  }

  /* ---- Initialisation de la variable globale 'surface' ---- */
  surface.data = (char *)malloc(ARRAY_LEN * sizeof(char));
  if (surface.data != NULL)
  {
    surface.size = 0;
    surface.capacity = ARRAY_LEN;
    surface.data[0] = '\0';
  }
  else
  {
    surface.size = 0;
    surface.capacity = 0;
    printf("Erreur malloc surface\n\r");
  }

  /* ---- Initialisation de la variable globale 'vitesse_consigne' ---- */
  vitesse_consigne.data = (char *)malloc(ARRAY_LEN * sizeof(char));
  if (vitesse_consigne.data != NULL)
  {
    vitesse_consigne.size = 0;
    vitesse_consigne.capacity = ARRAY_LEN;
    vitesse_consigne.data[0] = '\0';
  }
  else
  {
    vitesse_consigne.size = 0;
    vitesse_consigne.capacity = 0;
    printf("Erreur malloc vitesse_consigne\n\r");
  }

  for (;;)
  {
    // Publier les données du capteur laser arrière
    sprintf(sensor_dist_back_msg.data.data, "%d", (int)dist_back_vl53);
    sensor_dist_back_msg.data.size = strlen(sensor_dist_back_msg.data.data);
    rcl_publish(&publisher_dist_back, &sensor_dist_back_msg, NULL);

    // Publier les données du capteur IR gauche
    sprintf(sensor_IR_gauche_msg.data.data, "%d", (int)capteur_IR_gauche);
    sensor_IR_gauche_msg.data.size = strlen(sensor_IR_gauche_msg.data.data);
    rcl_publish(&publisher_IR_gauche, &sensor_IR_gauche_msg, NULL);

    // Publier les données du capteur IR droit
    sprintf(sensor_IR_droit_msg.data.data, "%d", (int)capteur_IR_droit);
    sensor_IR_droit_msg.data.size = strlen(sensor_IR_droit_msg.data.data);
    rcl_publish(&publisher_IR_droit, &sensor_IR_droit_msg, NULL);

    // Publier la vitesse réelle du moteur gauche
    sprintf(motor_speed_left_msg.data.data, "%d", (int)speed_left_actual);
    motor_speed_left_msg.data.size = strlen(motor_speed_left_msg.data.data);
    rcl_publish(&publisher_speed_left, &motor_speed_left_msg, NULL);

    // Publier la vitesse réelle du moteur droit
    sprintf(motor_speed_right_msg.data.data, "%d", (int)speed_right_actual);
    motor_speed_right_msg.data.size = strlen(motor_speed_right_msg.data.data);
    rcl_publish(&publisher_speed_right, &motor_speed_right_msg, NULL);

    rclc_executor_spin_some(&executor, RCL_MS_TO_NS(10));
    osDelay(10);
  }
}
//=========================================================================

int main(void)
{
  int ret = 0;
  int tab_dist[2];

  HAL_Init();
  SystemClock_Config();
  MX_GPIO_Init();
  MX_DMA_Init();
  MX_USART1_UART_Init();
  MX_USART2_UART_Init();
  MX_I2C1_Init();

  motorCommand_Init();
  quadEncoder_Init();
  // INIT Capteur IR avant
  captDistIR_Init();

  HAL_Delay(500);

  // INIT Capteur Laser arrière
  VL53L0X_init();
  VL53L0X_validateInterface();
  int T_ms = 20;
  VL53L0X_startContinuous(T_ms);
  int d_back_sens;

  // Mode aléatoire
  /*while(1){
    //Récupération des données capteur IR :
    captDistIR_Get(tab_dist);
    //Récupération des données capteur Laser arrière :
    d_back_sens = VL53L0X_readRangeContinuousMillimeters();

    if (tab_dist[0] > 1000 && tab_dist[1] > 1000){
      HAL_Delay(100);
      motorLeft_SetDuty(50);
      motorRight_SetDuty(50);

    }
    else if (tab_dist[0]<200 && tab_dist[1] <200){
      HAL_Delay(100);
      motorLeft_SetDuty(300);
      motorRight_SetDuty(300);

    }
    //else if(d_back_sens)
    HAL_Delay(200);
  }
*/

  // Affichage via UART2 sur Terminal série $ minicom -D /dev/ttyACM0
  printf("hello\r\n"); // REM : ne pas oublier le \n

  VL53L0X_init();

  ret = VL53L0X_validateInterface();
  if (ret == 0)
  {
    printf("VL53L0X OK\r\n");
  }
  else
  {
    printf("!! PROBLEME VL53L0X !!\r\n");
  }
  VL53L0X_startContinuous(0);

  int a, b;
  groveLCD_begin(16, 2, 0); // !! cette fonction prend du temps
  HAL_Delay(100);
  groveLCD_display();
  a = 5;
  b = 2;
  groveLCD_term_printf("%d+%d=%d", a, b, a + b);
  groveLCD_setCursor(1, 1);
  groveLCD_term_printf("hello test");

  HAL_Delay(50);

#if FIND_MOTOR_INIT_POS

  int16_t speed = 0;
  // RECHERCHE DE LA POSITION INITIALE ( 1er signal 'index' du capteur )
  // Evite une erreur pour une mesure de vitesse
  Left_first_index_reached = 0;
  while (Left_first_index_reached != 1)
  {
    motorLeft_SetDuty(130);
    HAL_Delay(SAMPLING_PERIOD_ms);
    speed = quadEncoder_GetSpeedL();
  }

  Right_first_index_reached = 0;
  while (Right_first_index_reached != 1)
  {
    motorRight_SetDuty(130);
    HAL_Delay(SAMPLING_PERIOD_ms);
    speed = quadEncoder_GetSpeedR();
  }

  motorLeft_SetDuty(100);
  motorRight_SetDuty(100);
  HAL_Delay(200);

  speed = quadEncoder_GetSpeedL();
  speed = quadEncoder_GetSpeedR();
#endif

  osKernelInitialize();

  /* créer le mutex pour 'commande' avant de démarrer le scheduler */
  cmd_mutex = xSemaphoreCreateMutex();
  if (cmd_mutex == NULL)
  {
    printf("Erreur création mutex commande\n\r");
  }

  xTaskCreate(microros_task, (const portCHAR *)"microros_task", 3000 /* stack size */, NULL, 24, NULL);
#if SYNCHRO_EX == EX1
  xTaskCreate(task_A, (const portCHAR *)"task A", 128 /* stack size */, NULL, 26, NULL);
  xTaskCreate(task_B, (const portCHAR *)"task B", 128 /* stack size */, NULL, 25, NULL);
#elif SYNCHRO_EX == EX2
  xTaskCreate(task_C, (signed portCHAR *)"task C", 128 /* stack size */, NULL, 28, NULL);
  xTaskCreate(task_D, (signed portCHAR *)"task D", 128 /* stack size */, NULL, 27, NULL);
#elif SYNCHRO_EX == EX3
  xTaskCreate(task_Dec, "task Dec", 128 /* stack size */, NULL, 30, NULL);
  xTaskCreate(task_MG, "task MG", 128 /* stack size */, NULL, 29, NULL);
  xTaskCreate(task_MD, "task MD", 128 /* stack size */, NULL, 28, NULL);
  xTaskCreate(task_LCD, "task LCD", 128 /* stack size */, NULL, 20, NULL);
#endif

  vSemaphoreCreateBinary(xSemaphore);
  xSemaphoreTake(xSemaphore, portMAX_DELAY);

  QMG = xQueueCreate(1, sizeof(struct AMessage));
  QMD = xQueueCreate(1, sizeof(struct AMessage));
  QLCD = xQueueCreate(1, sizeof(struct AMessage));

  osKernelStart();

  while (1)
  {
  }
}
//=========================================================================

/**
 * @brief  Period elapsed callback in non blocking mode
 * @note   This function is called  when TIM1 interrupt took place, inside
 * HAL_TIM_IRQHandler(). It makes a direct call to HAL_IncTick() to increment
 * a global variable "uwTick" used as application time base.
 * @param  htim : TIM handle
 * @retval None
 */
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
  if (htim->Instance == TIM4)
  {
    HAL_IncTick();
  }
}
//=========================================================================
void Error_Handler(void)
{
  __disable_irq();
  while (1)
  {
  }
}
//=========================================================================
#ifdef USE_FULL_ASSERT
/**
 * @brief  Reports the name of the source file and the source line number
 *         where the assert_param error has occurred.
 * @param  file: pointer to the source file name
 * @param  line: assert_param error line source number
 * @retval None
 */
void assert_failed(uint8_t *file, uint32_t line)
{
  /* USER CODE BEGIN 6 */
  /* User can add his own implementation to report the file name and line number,
     ex: printf("Wrong parameters value: file %s on line %d\r\n", file, line) */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */
