<a name = "Readme Power Control"></a>
<br />
<div align="center">
<h3 align="center">Power Control</a>
<p align="center">
    The Power Control algorithm developed for the CAT16X
        <br />
  </p>
</div>

<details>
    <summary> Table of Contents</summary>
    <ol>
        <li> <a href="#Intro">Introduction</a> </li>
        <li> <a href="#Intro">Plant Analysis</a> </li>
        <li> <a href="#Intro">Estructura de control</a> </li>
        <li> <a href="#Intro">Simulación</a> </li>
        <li> <a href="#Intro">Testing</a> </li>
        <li> <a href="#Intro">Posibles mejoras</a> </li>
    </ol>
</details>
<br />

# Introduction
Within the "Formula Student Rules, 2024 v. 1.1" the following rules are stated, referring to the limitations on the Tractive Systems power:

- EV 2.2.1 The TS power at the outlet of the TSAC must not exceed 80 kW.

- D 9.4.1 A violation is defined as using more than the maximum power, see EV 2.2, or exceeding the specified voltage, see EV 4.1.1, after a moving average over 500 ms is applied to the respective data logger signal, see EV 4.6.

- D 9.4.2 Each violation is a DQ for the fastest valid run of the event. If a  violation occurred during two runs, the two fastest valid runs will be DQ etc. .

# Plant 
The plant to be controlled is composed by the high voltage battery, followed by a high precision current measurement system (namely, IVT-S), the measured current powers the two MCUs, which, as explained before, convert the DC bus current into the three-phase AC current fed into the motors, generating the EMF to move the rotor. Resolver sensors are used to measure the angular velocity at each motor.  \textbf{Desarrollar mas}





