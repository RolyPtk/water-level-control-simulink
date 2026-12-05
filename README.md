
# Nonlinear Modeling and Advanced Control of a Water Level System: PI, Feedforward, Cascade and MPC

In this repo, the focus will be on identifying a nonlinear system, modelling the process and applying various controllers over the process of a laboratory water-level system identified from experimental data, with PI, feedforward, cascade and model predictive controllers implemented in Matlab & Simulink, and comparing their ability to reject disturbances occuring on the input and output flow of the system.


```bash
    code section here
```

```MATLAB
matlab code here
```


## Introduction


This project covers the process of understanding the system I'm working with, identifying its parameters, causes of nonliniarities, controller designs, and comparisons between their responses over the appearance of disturbances with the aim to maintain the water level inside the tank at a stable level.

The laboratory setup is an experimental Festo stand, with two tanks, a pump, voltage amplifier, valves, level sensor, flow sensors, signal converters (electric current to voltage), a PLC, and a motor. It is good to acknowledge that this stand was made to realize four types of automatic controls: level control, flow control, temperature control and pressure control.


![Experimental Festo stand](ImgSources/FestoStand.png)


A scheme for the level control of the stand is presented below.


![Simplified schematic of the level control system](ImgSources/SimplifiedSchematic.png)


The control of the level is made in the principle tank, which is the one above the other (Rezervor 1)

It is of paramount importance to understand the system you are working with before starting your work. The level control is implemented on a PLC, and the command signal is applied at the voltage amplifiers input which will, accordingly, change the input voltage of the pumps motor. The motor drives the pump, which introduces liquid into the main tank. In the main tank enters liquid with flow qi and exists with flow qe. The valves depend on the input and output liquid flow. The level of the water inside the main tank is measured by the ultrasonic level sensor (LT - Level Transmitter). The value given by the sensor is the actual value of the liquid level.

The input variable of the process is the voltage that commands the amplifier, and the output variable is the level of the water inside the main tank.

The scope of this project was to model, project and implement various systems to automatically control the level of water inside the main tank. The implementation of strategic controllers with the purpose of maintaining the level of water at the desired value and fast rejection of disturbances is considered. These disturbances appear by modifying the valves states (either on the input flow or the output flow).


## Modelling the Plant

    
### Amplifier

- input variable to the amplifier : voltage ua (0 - 10 V)
- output variable of the amplifier : voltage um (0 - 24 V)

The amplifier controls the motor that drives the pump. On the input of the amplifier, a voltage is applied (ua) given by the automatic controller.


![Amplifier static characteristic](ImgSources/Amplifier.png)


As presented the static characteristic of the amplifier in the image above, it can be observed that when the input voltage ua is going past the threshold of 8.1 V, the slope of characteristic changes. Therefore, in order to obtain a model that is as close to the real one as possible, when the input voltage reaches the threshold of 8.1V, the characteristic is expressed as :

$$
u_m =
\begin{cases}
2.2\, u_a & u_a \le 8.1 \text{ V} \\
2.2\, u_a + 5\,(u_a - 8.1) & u_a > 8.1 \text{ V}
\end{cases}
$$

In theory, the output voltage is 0-24 V, but in practice, the output voltage is between 0-22 V. Hence, the maximum output voltage is 22 V.


![Amplifier implementation in Simulink](ImgSources/AmplifierSimulink.png)


In order to make the Simulink implementation work the right way, the Threshold value of 8.1 V needs to be set inside the Switch Block and the saturation value of the output voltage in the Saturation Block to 22 V (Upper Limit = 22, Lower Limit = 0).

### Motor

- input variables : voltage um (0-22 V) ; electric current im 
- output variables : speed of the motor n

Because the dynamics of the motor is characterized by very small time constants compared to the process time constants, only the steady state regime ecuation of the motor are considered.

$$

// ecuatiile motorului

$$


The contra-electromotive voltage is proportional to the speed, and the constant km depends on the construction of the motor. The torque is proportional to the value of the motor current, the constant of proportionality km being the same with the contra-electromotive voltage.

$$


// ecuatii 2.4

$$

The simulink implementation is presented below. We will not determine the proportionality constant km, therefore the output of the motor is not the speed n, but rather km*n. The constant km is determined experimentally along with the other constants in the pump model.


![Motor model implementation in Simulink](ImgSources/MotorSimulink.png)

The electric current im can be obtained based on the water level in the tank, flow and the pumps efficiency. Thus, before computing im, the characteristic and efficiency of the pump need to be determined.

### Pump

- inputs : motor speed km*n ; water level in the main tank h 
- output : input flow into the main tank qi

In order to determine the flow generated by the pump, the characteristics of the pump and of the setup need to be made. However, determining the functional characteristic of the pump in the analytical way required complex computation solution and is unpractical. Therefore, the functional characteristic of the pump was determined based on experimental trials on the laboratory setup. A function has been found, f(qi, Pp, n) = 0, which approximates the best the real characteristic of the pump : 

$$

// ecuatia pompei 2.5

$$

where Pp is the pressure generated by the pump, n the speed of the pump and qi the liquids flow through the pump, and the coefficients k1', k2' and k3' are constants values given for the pump.

The input flow into the tank, qi, is expressed as :

```math
q_i = \frac{k_2 n + \sqrt{\left[k_2^2 + 4(k - k_3)k_1\right] n^2 - 4(k - k_3) P_v}}{2(k - k_3)}
```

![Pump implementation in Simulink](ImgSources/PumpSimulink.png)

### Pump Efficiency




![Pump Efficiency implementation in Simulink](ImgSources/PumpEfficiencySimulink.png)

### Rotoric Current 




![Rotor current implementation in Simulink](ImgSources/RotorCurrentSimulink.png)

### Tank 


![Tank implementation in Simulink](ImgSources/TankSimulink.png)

### Level Sensor 



### Filter 



![Filter block implementation in Simulink](ImgSources/FilterSimulink.png)
