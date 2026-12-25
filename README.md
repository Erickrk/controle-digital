[![LinkedIn][linkedin-shield]][linkedin-url]
# Controle_Digital (Digital Control)
Repository with the code for an application developed in C++ for the Digital Control course at CEFET-RJ, Maracanã campus. An overview diagram of the project is available below:

<p align="center">
  <img src="https://github.com/Erickrk/Controle_Digital/blob/main/images/Projeto%20Digital.png" alt="Project diagram"/>
</p>

The goal was to build a solution capable of telemetry and control of an electric motor. To do this, we used the MQTT communication protocol and a PID control algorithm. In addition, InfluxDB was used to manage the database and build the dashboard.


## Components used:
- Two motors of the kind usually found in robotics kits (the yellow ones);
- One H-bridge module with the L298;
- One optical encoder;
- One 30-slot optical encoder disc;
- One ESP32;
- One 5V breadboard power supply; and
- Two breadboards and jumper wires.


Development was done with the PlatformIO plugin, which explains the folder layout. Libraries that are not available through the PlatformIO library manager have a link to their GitHub page in the code.


## Screenshot of the application running:
<p align="center">
  <img src="https://github.com/Erickrk/Controle_Digital/blob/main/images/app.png" alt="Application"/>
</p>


## This repository contains:
- Encoder4LinReg: used to compare the rotation measured by the ESP through the encoder with the parameters passed to the motion function. Its purpose is to help collect data that can be used in a linear regression.
- MotorControl: built without any of the connectivity features (Wi-Fi and MQTT), in order to better understand the system and its PID parameters.
- MotorControl_mqtt: the final code presented in the course. It implements Wi-Fi, MQTT and PID on the ESP32.
- Server_side: the application that runs on the server side. It talks to the MQTT broker and integrates with InfluxDB.


## Some suggested improvements to the project:
- Change the variable types to uintx_t;
- Study the derivative term in more depth;
- Integrate with MATLAB, which could be useful for adding an observer;
- Build libraries to make the code more modular;
- Implement FreeRTOS, perhaps dedicating one core to connectivity and another to control;
- Split the connectivity and control code across two separate microcontrollers that communicate with each other; and
- Higher-quality motors may give smoother responses, so it could be worth testing different models. 

## Acknowledgements: 
This work was made much easier thanks to the effort of [Igor Kelvin](https://github.com/igorkelvin), who helped define the project's scope and requirements, tune the PID algorithm and implement the digital filters. Also, the help of Isvaldo Ferndandes, CTO of @Squair, was essential for applying InfluxDB in this solution.
Many thanks to both of them, as well as to everyone responsible for the content listed in the References section.


## References:
- [Video playlist of another IoT solution using different technologies (Node-RED and IBM Watson)](https://www.youtube.com/watch?v=T-Xg15Iokhg&list=PLSfFtg91FAVEDSOPn_OqHtFy3zzFNB2Q-)
- [The ESP32 "bible" (Kolban's book on ESP32)](https://leanpub.com/kolban-ESP32)
- [Code for the web application built by the 2019.2 Digital Control class](https://github.com/igorkelvin/controle-digital-de-motor-dc)
- [Code written by the 2019.1 Digital Control class](https://github.com/piradata/motor_control)
- [External interrupts on the ESP32](https://diyprojects.io/esp32-how-use-external-interrupts-arduino-code/#.X6MfJ6vPyCo)
- [General explanation of optical encoders](https://www.usinainfo.com.br/blog/sensor-de-velocidade-arduino-medindo-a-rotacao-de-motores/)
- [Basic PID tutorial on Arduino](https://www.arrow.com/en/research-and-events/articles/pid-controller-basics-and-tutorial-pid-implementation-in-arduino)
- [Main source for the control algorithm used](https://www.element14.com/community/community/arduino/blog/2020/01/06/simple-arduino-dc-motor-control-with-encoder-part-2)
- [Video explaining some PID concepts in practice](https://www.youtube.com/watch?v=AN3yxIBAxTA)
- [A concept very close to the application presented here](https://www.youtube.com/watch?v=QSIksPKndEs)


[linkedin-shield]: https://img.shields.io/badge/-LinkedIn-black.svg?style=for-the-badge&logo=linkedin&colorB=555
[linkedin-url]: https://www.linkedin.com/in/silva-erick/
