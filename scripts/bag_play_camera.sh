#!/bin/bash

# Script per riprodurre un bag file che contiene i dati della camera (COMPRESSI)
# sposta il tuo script in save_videos e modifica BAG_DIR per puntare al bag file corretto.

ROS_SETUP="/opt/ros/jazzy/setup.bash"
BAG_DIR="data/bagdata/only_camera_logging/tre_palle/only_camera_logging_compressed_0.mcap"
TOPIC="/camera/camera/color/image_raw"

# ==========================================
# VARIABILI DI AUTOMAZIONE DEL SALVATAGGIO VIDEO
# ==========================================
SAVE_VIDEO=true                        # Metti a 'false' per la sola visualizzazione in loop
VIDEO_NAME="trepalle_vistacamera.mp4"  # Nome del file di output (prova .avi se .mp4 dà problemi di codec)
# ==========================================

START_TIME=30.0            # Taglio iniziale (secondi)

if [ "$SAVE_VIDEO" = true ]; then
    echo "Modalità: Registrazione Video attivata..."

    # 1. Avvia video_recorder in ascolto sul topic compresso
    gnome-terminal --tab --title="Video Recorder" -- bash -c \
        "source ${ROS_SETUP} && \
         ros2 run image_view video_recorder \
            --ros-args \
            -r image:=${TOPIC} \
            -p image_transport:=compressed \
            -p filename:=${VIDEO_NAME}; \
         exec bash"

    sleep 2

    # 2. Riproduci il bag file SOLO per la durata e l'inizio desiderati (no loop)
    gnome-terminal --tab --title="Bag Playback (Taglio)" -- bash -c \
        "source ${ROS_SETUP} && \
         echo 'Inizio riproduzione per il salvataggio...' && \
         ros2 bag play ${BAG_DIR} --start-offset ${START_TIME}; \
         exec bash"

else
    echo "Modalità: Sola Visualizzazione attivata..."

    # 1. Riproduzione Bag File in loop
    gnome-terminal --tab --title="Bag Playback" -- bash -c \
        "source ${ROS_SETUP} && \
         ros2 bag play ${BAG_DIR} --start-offset ${START_TIME}  --loop; \
         exec bash"

    sleep 2

    # 2. image_view per guardare lo stream compresso
    gnome-terminal --tab --title="Image View" -- bash -c \
        "source ${ROS_SETUP} && \
         ros2 run image_view image_view \
            --ros-args \
            -r image:=${TOPIC} \
            -p image_transport:=compressed; \
         exec bash"
fi