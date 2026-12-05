
# Nonlinear Modeling and Advanced Control of a Water Level System: PI, Feedforward, Cascade and MPC

In this repo, the focus will be on identifying a nonlinear system, modelling the process and applying various controllers over the process of a laboratory water-level system identified from experimental data, with PI, feedforward, cascade and model predictive controllers implemented in Matlab & Simulink, and comparing their ability to reject disturbances occuring on the input and output flow of the system.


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


### Appendix

The Matlab code containing all the necessary variables that you need in order to run the simulation are so far:

```MATLAB
clc; clear;

k1 = 0.624;
k2 = -0.015;
k3 = -0.0006;
k = 0.035;

k11 = k2^2 + 4*(k-k3)*k1;
k12 = 8*(k-k3);
k13 = 2*(k-k3);

keta = 8*1e-5;

C = 9;

% however, nothing will happen since there's no input, or scopes on the output...
% please refer to the next section of this document
```


## Classic PI Controller


In this section, a classical PI controller with negative feedback is implemented.
Note that we are controlling the level of water in the tank, to follow the reference, that's what we will do in this section.

The controller is tuned on a linear model of the plant: its structure is derived analytically and its coefficients are identified from experimental data.

Consider applying a voltage step on the input of the plant, uc = 5V. Place a step signal on the input of the plant, and set its step time to 0, starting value to 0, final value to ua0 (5V).

```matlab
ua0 = 5; %V
```

The response of the system seems to grow exponentially, and reach the steady-state value of the height at 10.5 cm, and the flow reaches it's final value at 29.2 cmc/s.

![First height plot](ImgSources/Height5V.png)

![First flow plot](ImgSources/Flow5V.png)

This way, we found the initial conditions for our system.

```matlab
h0 = 10.5;
q0 = 29.2;
```

The initial conditions must be inserted into the integral blocks inside the Filter block (here it takes the flow q0) and in the Tank block (here it takes the height h0). Supposing that there will be no variations of more than 20% of these values, we will determine a linear mathematical model to describe the system around our operating point. 

Next, if we consider a step input to the plant of 5.5V (10% more from ua0), it can be observed that we output response is, of course, exponential.

```matlab
% step input variation of 10%
ua1 = ua0* 10/100 + ua0;
```

Make sure to change the starting value of the step signal to ua0 and the final value to ua1. The plots should give

![5.5V step input height](ImgSources/Height55V.png)

![5.5V step input flow](ImgSources/Flow55V.png)

```matlab
%new values from the plots

h1 = 13;
q1 = 32.5;
```

This behaviour is equivalent to a first order Transfer Function. A first order TF has the following structure 

```math
H_p(s) = \frac{k_p}{T_ps + 1}
```
We can now find kp and Tp. The proportional gain is found by computing the ratio between the variations of the height (output) and of the voltage (input). Note that the transducer has an output of voltage equal to 1/3, thus

```matlab
dh = h1 - h0;
dua = ua1 - ua0;
dq = q1 - q0;

kp = dh / 3 / dua;
Tp = 160;

Hp = tf([kp],[Tp 1]);
```

```math
k_p = \frac{\frac{𝛥h}{3}}{𝛥u_a} = \frac{2.5}{3*0.5} = 1.67
```

The time constant of the plant, Tp, is determined using the 63% rule. The time when h reaches 63% of its final value.

```math
h_0 + 0.63 * 𝛥h = 12.075  => Tp = 160 [s]
```

// maybe include an img here to show how to read off of a graph

```math
H_p(s) = \frac{1.67}{160s+1}
```

In order to tune the PI controller, it's imposed that the closed loop process to have a behaviour of a first order system. 

```math
H_o(s) = \frac{1}{T_os+1}
```

where To is the time constant of the closed loop system.

```math
T_o = \frac{T_p}{4} = 40 [s]
```

```math
H_o(s) = \frac{1}{40s+1} 
```
```matlab
%in matlab
To = Tp / 4;
Ho = tf(1,[To 1]);
```

Using the following relation, the controller's structure is determined

```math
H_R(s) = \frac{1}{H_p(s)} * \frac{H_o(s)}{1 - H_o(s)}
```

It results

```math
H_R(s) = 2.395(1 + \frac{1}{160s})
```

From this result we get P = 2.395 and I = 2.395 / 160 = 0.014

```matlab
P = 2.395;
I = P / Tp;
```

The Simulink model should look like 

![Classic PI Model](ImgSources/ClassicPISimulink.png)

where the PID controller has its parameters set to the values obtained at the result relation (P, I and D = 0), and the Form set to Parallel instead of Ideal.
Since we have initial conditions inside the integrators of the plant, for the flow and the height, it is necessary to set the initial condition in the PID block as well. Depending on what parameter is controlled (in this case the output of the controller is the input voltage of the plant), the initial condition is set accordingly (this time it's ua0 = 5V). You can find the Integrator inside the PID block at Initialization section.

![PID block configuration](ImgSources/PIDblockConfig.png)

![Initialization pid block](ImgSources/PIDinitialization.png)

The step signal also needs to be configured to have its starting value h0 and final value h1.

![Height block configuration](ImgSources/HstepBlockConfig.png)

The height reaches the steady-state value much faster now

![Classic PI Response Height](ImgSources/ClassicPIResponse.png)

## Disturbances

We can simulate disturbances on the input and output flows of the main tank. In reality this would be caused by the valves inside the setup, modifying the value of the constant C. In order to simulate the disturbance on the output flow in Simulink, we generate it by using a step signal on the output flow qe of the tank.


The Tank Model in Simulink is modified to

![Tank Simulink Model](ImgSources/DisturbanceTankSimulink.png)

in which the step signal is configured to have the starting value 0 and final value 2. The step time can be set to any time that is simulated by us, for instance 250.

![Qe disturbance configuration](ImgSources/QeDisturbanceConfiguration.png)


The response of the system, having a generated disturbance on the output flow is


// insert response of the system to disturbance at qe


In order to simulate a disturbance on the input flow qi of the tank, we will apply a step signal between the output of the pump and input of the reservoir. The implementation in Simulink is shown in the following scheme.

![Input disturbance Simulink](ImgSources/DisturbanceQiSimulink.png)


Block configuration for input flow disturbance

![Qi disturbance configuration](ImgSources/QiBlockConfiguration.png)

## Feedforward Control

So far we've seen that the disturbances get rejected (the response goes back to the reference value and remains stable), however, we would like to increase the performances of rejecting disturbances. Therefore, we can improve this performance on the output flow qe of the tank by applying the Feedforward control technique.



![Feedforward Simulink Model](ImgSources/FeedforwardModel.png)
## Cascade Control

## Cascade + Feedforward Control



![Cascade + Feedforward Model](ImgSources/CascadeFeedforwardModel.png)
## Model Predictive Control
