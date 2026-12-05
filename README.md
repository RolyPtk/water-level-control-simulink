
# Nonlinear Modeling and Advanced Control of a Water Level System: PI, Feedforward, Cascade and MPC

In this repo, the focus will be on identifying a nonlinear system, modelling the process and applying various controllers over the process of a laboratory water-level system identified from experimental data, with PI, feedforward, cascade and model predictive controllers implemented in Matlab & Simulink, and comparing their ability to reject disturbances occuring on the input and output flow of the system.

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

// amplifier image
![Amplifier static characteristic](ImgSources/amplifier.png)

As presented the static characteristic of the amplifier in the image above, it can be observed that when the input voltage ua is going past the threshold of 8.1 V, the slope of characteristic changes. Therefore, in order to obtain a model that is as close to the real one as possible, when the input voltage reaches the threshold of 8.1V, the characteristic is expressed as :


```math
u_m =
\begin{cases}
2.2\,u_a & u_a \le 8.1\ \text{V} \\
2.2\,u_a + 5\,(u_a - 8.1) & u_a > 8.1\ \text{V}
\end{cases}
```

In theory, the output voltage is 0-24 V, but in practice, the output voltage is between 0-22 V. Hence, the maximum output voltage is 22 V.

![Amplifier implementation in Simulink](ImgSources/AmplifierSimulink.png)

In order to make the Simulink implementation work the right way, the Threshold value of 8.1 V needs to be set inside the Switch Block and the saturation value of the output voltage in the Saturation Block to 22 V (Upper Limit = 22, Lower Limit = 0).

### Motor

- input variables : voltage um (0-22 V) ; electric current im 
- output variables : speed of the motor n

Because the dynamics of the motor is characterized by very small time constants compared to the process time constants, only the steady state regime ecuation of the motor are considered.


```math
e_m = k_m n = u_m - R_m i_m, \qquad R_m = 3\ \Omega
```

The simulink implementation is presented below. The output is taken as km*n to avoid identifying km


![Motor model implementation in Simulink](ImgSources/MotorSimulink.png)

The electric current im can be obtained based on the water level in the tank, flow and the pumps efficiency. Thus, before computing im, the characteristic and efficiency of the pump need to be determined.

### Pump

- inputs : motor speed km*n ; water level in the main tank h 
- output : input flow into the main tank qi

In order to determine the flow generated by the pump, the characteristics of the pump and of the setup need to be made. However, determining the functional characteristic of the pump in the analytical way requires complex computations and is unpractical. Therefore, the functional characteristic of the pump was determined based on experimental trials on the laboratory setup. Thus :

```math
P_p = k_1 n^2 + k_2 n q_i + k_3 q_i^2
```

```math
P_c = P_v + k q_i^2
```

```math
P_v = 2h
```

where Pp is the pressure generated by the pump, n the speed of the pump and qi the liquids flow through the pump.

By setting Pp = Pc input flow into the tank, qi, is expressed as :

```math
q_i = \frac{k_2 n + \sqrt{\left[k_2^2 + 4(k - k_3)k_1\right] n^2 - 4(k - k_3) P_v}}{2(k - k_3)}
```

This equation can be simplified by the constants k11, k12, and k13.

```math
k_{11} = k_2^2 + 4(k - k_3)k_1
```

```math
k_{12} = 4(k - k_3)P_v = 8(k - k_3)
```

```math
k_{13} = 2(k - k_3)
```

results 

```math
q_i = \frac{k_2 n + \sqrt{k_{11} n^2 - k_{12}}}{k_{13}}
```

The values for the constants are :

```math
k_1 = 0.624, \quad k_2 = -0.015, \quad k_3 = -0.0006, \quad k = 0.035
```

![Pump model implementation in Simulink](ImgSources/PumpSimulink.png)


### Pump Efficiency

The efficiency of the pump can be computed as the ratio between the hydraulic power Ph and the electric power Pe.

```math
\eta = \frac{P_H}{P_E} = k_\eta u_m q
```

```math
P_E = u_m i_m
```

```math
P_H = \frac{q \rho g P_p}{3.6 \cdot 10^3}
```

```math
k_\eta = 8 \cdot 10^{-5}
```

![Pump Efficiency Model in Simulink](ImgSources/PumpEfficiencySimulink.png)


Note that keta has the value of k_𝜂

### Rotoric Current 

The current equation can be obtained based on the pumps efficiency equations.

```math
i_m = \frac{P_H}{u_m \eta} = \frac{q \rho g P_p}{u_m \eta}
```

```math
i_m = \frac{q\,(2h + k q^2)}{10^4\, u_m\, \eta}
```


![Rotor Current model implementation in Simulink](ImgSources/RotorCurrentSimulink.png)


Note that the constant 0.001 is considered to evade any errors that causes division by 0.

### Tank 

- input : flow qi
- output: flow qe

The main tank has a constant section A, and is feeded through the upper part of its structure. In this project, the output flow is described by the following relation :

```math
q_e = C\sqrt{h}
```
where C is a coefficient that depends on the output valve. By applying the mass balance law, the relation becomes:

```math
\frac{dV}{dt} = q_i - q_e
```

As mentioned before, the area is constant, hence 
```math
\frac{dV}{dt} = S\frac{dh}{dt} \;\Rightarrow\; S\frac{dh}{dt} = q_i - q_e
```
This is a nonlinear equation due to the sqrt of the level of water inside the tank. Thus,

```math
h = \int \frac{1}{S}\left(q_i - C\sqrt{h}\right)\,dt
```

The simulink diagram for the model of the tank is presented below.

![Tank implementation in Simulink](ImgSources/TankSimulink.png)


### Level Sensor 

- input : water level h 
- output : voltage u 

The transducer's characteristic is simple and linear.

```math
k_{SN} = \frac{30\ \text{cm}}{10\ \text{V}} = 3\ \frac{\text{cm}}{\text{V}}
```

![Transducer Model in Simulink](ImgSources/TransducerScheme)

The diagram below shows the Plant's scheme, with its connections.



### Filter 

Running the previous Plant scheme will give an error due to an algebraic loop existence, because we are trying to acquire the motor's current before its even computed. This can be avoided by adding a filter block, that will act as a delay for the signal. The filter is built as a 1st order Transfer Function, with a time constant of 1s, an integrator and a negative feedback connection. This build will allow us to set the initial conditions for our plant.

```math
H_{filter}(s) = \frac{1}{s + 1}
```

The Filter's Block model in Simulink is presented below.

![Filter Model in Simulink](ImgSources/FilterSimulink.png)



The final scheme, including the filter block in the plant is presented in the next image.


![Plant Model](ImgSources/PlantInternalConnectionsSimulink.png)


## Classic PI Controller
