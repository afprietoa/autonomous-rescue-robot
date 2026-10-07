// src/main.cpp — punto de entrada: crea tareas FreeRTOS e inyecta dependencias
//
// TODO: crear instancias de HAL, drivers, percepción, WorldModel, Planner, Agent y Safety (inyección de dependencias)
// TODO: crear tareas según spec §3.5: task_safety, task_motion, task_arm, task_imu (core 1);
//       task_agent, task_perception, task_planner, task_thermal, task_audio, task_env, task_camera, task_comms (core 0)
// TODO: arrancar en el estado BOOT → SELFTEST de MissionFsm

#include <Arduino.h>

void setup() {
    // TODO: inicializar Serial, HAL, drivers y tareas
}

void loop() {
    // TODO: vacío; el trabajo vive en tareas FreeRTOS (vTaskDelete(nullptr))
}
