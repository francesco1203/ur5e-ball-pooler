/*NOMI PER I TOPIC, AZIONI, SERVIZI ecc.. della rete ROS2*/

#pragma once
#include <string>


/*TOPIC*/

   //created
   const std::string SHOT_PARAMS_TOPIC = "/shot_params";                                                    // topic per i parametri di tiro (direction_angle_deg, impact_shot_velocity)

   //for logging
   const std::string JOINT_STATES_TOPIC = "/joint_states";                                                  // topic per lo stato dei giunti del robot (sensor_msgs/JointState) 
   const std::string CARTESIAN_POSE_TOPIC = "/tcp_pose_broadcaster/pose";                                   // topic per logging della posa cartesiana del robot (geometry_msgs/PoseStamped)
   const std::string CARTESIAN_TWIST_TOPIC = "/tcp_twist";                                                  // topic per logging della velocità cartesiana del robot (geometry_msgs/TwistStamped)                         
   const std::string CONTROLLER_STATE_TOPIC = "/scaled_joint_trajectory_controller/controller_state";       // topic per lo stato del controller
   const std::string WRENCH_TOPIC = "/force_torque_sensor_broadcaster/wrench";                              // topic per logging della forza/coppia misurata dal sensore (geometry_msgs/WrenchStamped)
   const std::string WRENCH_FILTERED_TOPIC = "/force_torque_sensor_broadcaster/wrench_filtered";            // topic per logging della forza/coppia filtrata dal sensore (geometry_msgs/WrenchStamped)

   //camera topics (da real_sense_camera)
   const std::string RGB_IMAGE_TOPIC = "/camera/camera/color/image_raw";                                // topic per l'immagine RGB della camera
   //const std::string DEPTH_IMAGE_TOPIC = "/camera/camera/depth/image_rect_raw";                       // topic per l'immagine di profondità della camera non allineata
   const std::string DEPTH_IMAGE_TOPIC = "/camera/camera/aligned_depth_to_color/image_raw";             // topic per l'immagine di profondità della camera allineata a color
   const std::string CAMERA_INFO_TOPIC = "/camera/camera/color/camera_info";                            // topic per le informazioni della camera (uguale a quelle di aligned)
   

/* SERVIZI */
   const std::string BUILD_SCENE_SERVICE = "/build_scene";                 // servizio per costruire la scena (biliardo + palline)
   const std::string REMOVE_WHITE_BALL_SERVICE = "/remove_white_ball";     // servizio per rimuovere la pallina bianca
   const std::string ADD_WHITE_BALL_SERVICE = "/add_white_ball";           // servizio per aggiungere la pallina bianca
   const std::string FREEZE_TF_SERVICE = "/freeze_balls_tf";               // servizio per congelare le TF delle palline
   const std::string LOG_ON_OFF_SERVICE = "/log_on_off";                   // servizio per abilitare/disabilitare il logging su file (cartesian, joint, controller)
   const std::string TOGGLE_GAME_ENGINE_SERVICE = "/toggle_game_engine";   // servizio per attivare/disattivare il calcolo dei parametri di tiro (motore di gioco)

