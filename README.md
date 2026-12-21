# Robot mobile · STM32, FreeRTOS et ROS 2

> Un robot mobile piloté par une architecture répartie sur trois niveaux : un PC Linux qui commande et observe, un Raspberry Pi qui sert de passerelle micro-ROS, et une carte STM32 qui lit les capteurs et asservit les moteurs en temps réel.

<p align="center"><img src="docs/img/robot.png" width="60%" alt="Le robot mobile"></p>

**Projet d'équipe · ENIB, 4e année · automne 2026**
`STM32F411` `C` `FreeRTOS` `micro-ROS` `ROS 2` `Raspberry Pi 4` `Python` `PyQt5` `OpenCV` `asservissement PI`

---

## Architecture

```mermaid
flowchart LR
    PC["PC Linux<br/>IHM PyQt · ROS 2"] <-->|"Wi-Fi · topics ROS 2"| RPI["Raspberry Pi 4<br/>agent micro-ROS<br/>caméra, suivi de couleur"]
    RPI <-->|"UART · micro-ROS"| STM["STM32 Nucleo F411<br/>FreeRTOS"]
    STM -->|PWM| MOT["2 moteurs + codeurs"]
    IR["2 capteurs IR"] -->|analogique| STM
    TOF["Télémètre VL53L0X"] -->|I²C| STM
    STM -->|I²C| LCD["Écran Grove LCD"]
```

Les trois niveaux communiquent par des **topics ROS 2** :

| Topic | Sens | Contenu |
|---|---|---|
| `/command/move` | PC → STM32 | mode de fonctionnement et déplacements manuels |
| `/command/vitesse` | PC → STM32 | vitesse maximale |
| `/camera/bary_x`, `/camera/surface` | Raspberry Pi → STM32 | position et taille de l'objet suivi |
| `/sensor/IR_gauche`, `/sensor/IR_droit`, `/sensor/dist_back` | STM32 → PC | distances aux obstacles |
| `/motor/speed_left`, `/motor/speed_right` | STM32 → PC | vitesses mesurées des moteurs |

## Fonctionnement

- **Quatre modes** choisis depuis l'IHM : arrêt, manuel (avant, arrière, gauche, droite), déplacement aléatoire avec évitement d'obstacles, et **suivi d'objet** à partir de la caméra.
- **Sécurité** : en mode manuel, l'avance est bloquée si un obstacle est détecté devant.
- L'écran LCD affiche le mode en cours.
- Plusieurs **tâches FreeRTOS** se partagent le travail : asservissement de chaque moteur, décision selon le mode, affichage, communication micro-ROS. Elles échangent par **files de messages**, avec des **sémaphores** pour la synchronisation.

## Ce que j'ai réalisé

Nous avons travaillé ensemble sur l'ensemble du robot, du PC jusqu'aux moteurs. J'ai participé à toutes les parties :

- **Asservissement de vitesse des moteurs** : réponse du moteur à un échelon avec une mesure toutes les **5 ms**, identification du gain et de la constante de temps, puis programmation et réglage du **correcteur PI** (tâches `task_MG` et `task_MD` dans `main.c`).
- **Temps réel sous FreeRTOS** : organisation des tâches, files de messages et sémaphores, logique des quatre modes de conduite, détection d'obstacles, affichage LCD.
- **Communication ROS 2 et micro-ROS** : publications et abonnements entre la STM32, le Raspberry Pi et le PC (commandes, vitesses mesurées, capteurs, position de l'objet suivi).
- **IHM de commande en PyQt** : envoi des commandes et du mode au robot, affichage en temps réel des capteurs, des vitesses des moteurs et de la vidéo.
- **Mise en route et essais** de la chaîne complète PC ↔ Raspberry Pi ↔ STM32.

## Ce que j'en retiens

Raisonner sur **toute la chaîne**, du PC jusqu'au moteur : vérifier le réseau, identifier les liaisons série, contrôler les types de messages, lire les traces et tester chaque fonction avant de l'intégrer. Comparer la simulation au comportement réel m'a aussi montré le poids de l'échantillonnage et de la saturation de la commande sur le réglage d'un correcteur.

## Contenu du dépôt

```text
├── stm32_base_robot/        projet STM32CubeIDE (Nucleo-F411RE, FreeRTOS, micro-ROS)
│   └── Core/Src/main.c      tâches, asservissement PI, modes, publications et abonnements micro-ROS
├── ihm_ros2/py_ihm/         paquet ROS 2 de l'IHM PyQt (vidéo, capteurs, courbes de vitesse, commandes)
└── docs/img/
```

## Reconstruire

- **STM32** : le dépôt contient le code source (`Core/`) et la configuration `base_robot.ioc`. Les pilotes HAL et FreeRTOS se régénèrent en ouvrant ce fichier dans STM32CubeMX ou STM32CubeIDE. La bibliothèque précompilée micro-ROS n'est pas incluse pour des raisons de taille ; elle se génère avec [micro_ros_stm32cubemx_utils](https://github.com/micro-ROS/micro_ros_stm32cubemx_utils).
- **IHM** : copier `ihm_ros2/py_ihm` dans le `src/` d'un espace de travail ROS 2, puis `colcon build` et `ros2 run py_ihm ihm_ros2`.
- **Raspberry Pi** : lancer l'agent micro-ROS sur la liaison série reliée à la Nucleo.

---

Projet réalisé à l'ENIB à partir de la base de travail fournie par Vincent Kerhoas, que nous remercions pour son accompagnement.
