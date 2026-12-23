package house_infiltration_air_water_heat_pump

package Trano
  package Occupancy
    model OccupancyCo2

  // ---- Original parameters (kept) ----
  parameter Real occupancy[:]=3600*{7,19}
    "Occupancy table, each entry switching occupancy on or off";

  parameter Real gain[:, :]=[35; 70; 30]
    "Gain to convert from occupancy (per person) to radiant, convective and latent heat in [W/m2] ";

  parameter Real k=1/6/4
    "Heat gain if occupied";

  parameter Boolean firstEntryOccupied=true
    "Set to true if first entry in occupancy denotes a changed from unoccupied to occupied";
  parameter Real lightingPower = 0 "Heat released by the lighting per floor area, all day (W/m2)";
  parameter Real lightingRadiantFraction = 0.4 "Radiant share of the lighting heat";
  parameter Real equipmentPower = 0 "Heat released by the equipment per floor area, all day (W/m2)";
  parameter Real equipmentRadiantFraction = 0.4 "Radiant share of the equipment heat";

  // ---- Added parameters for CO2-based occupancy ----
  parameter Real AFlo =  24       "Zone floor area (m2)";
  parameter Real hRoom = 2.7      "Zone height (m)";
  parameter Real ACH =   1.0      "Air changes per hour (1/h)";
  parameter Real ppmOut = 420     "Outdoor CO2 (ppm)";
  parameter Real gCO2 =   5.2e-6  "Per-person CO2 generation (m3/s, ~1.2 met)";

  final parameter Real V =     AFlo*hRoom   "Zone volume (m3)";
  final parameter Real QVent = V*ACH/3600   "Ventilation flow (m3/s)";

  // Observable signals (handy for plotting / debugging)
  Real N       "Estimated occupants in zone";
  Real density "Occupant density (people/m2)";

  Modelica.Blocks.Math.MatrixGain gai2(K=gain)
    "Gain to convert from occupancy (per person) to radiant, convective and latent heat in [W/m2] "
    annotation (Placement(transformation(extent={{18,-12},{38,8}})));
  extends Modelica.Blocks.Interfaces.MO(final nout=3);
  Modelica.Blocks.Routing.RealPassThrough co2
    annotation (Placement(transformation(extent={{-94,26},{-68,52}})));

  Modelica.Blocks.Interfaces.RealOutput occupantDensity(unit="1/m2")
    "Occupants per floor area";
  Modelica.Blocks.Interfaces.RealOutput relativeGains[3]
    "Occupancy relative to k (people), machines and lights (none)";

equation
  // Linear steady-state inversion of the CO2 mass balance
  N        = max(0, QVent*(co2.y - ppmOut)*1e-6/gCO2);
  density  = N/AFlo;
  gai2.u[1] = density;
  occupantDensity = density;
  relativeGains = {if k > 0 then density/k else 0, 0, 0};

  y = gai2.y + {lightingPower*lightingRadiantFraction + equipmentPower*equipmentRadiantFraction,
    lightingPower*(1 - lightingRadiantFraction) + equipmentPower*(1 - equipmentRadiantFraction), 0};
  annotation (Icon(coordinateSystem(preserveAspectRatio=false), graphics={
    Ellipse(extent={{10,70},{-26,34}}, lineColor={28,108,200}),
    Line(points={{-8,34},{-8,-26}}, color={28,108,200}),
    Line(points={{-8,-26},{-48,-68}}, color={28,108,200}),
    Line(points={{-8,-26},{34,-70},{32,-70}}, color={28,108,200}),
    Line(points={{-8,20},{-48,-8}}, color={28,108,200}),
    Line(points={{-8,20},{44,-8}}, color={28,108,200})}),    Diagram(
    coordinateSystem(preserveAspectRatio=false)));
end OccupancyCo2;


    model SimpleOccupancy
        parameter Real ACH =   1.0      "Air changes per hour (1/h)";
      parameter Real occupancy[:]=3600*{7,19}
    "Occupancy table, each entry switching occupancy on or off";

      parameter Real gain[:, :]=[35; 70; 30]
    "Gain to convert from occupancy (per person) to radiant, convective and latent heat in [W/m2] ";

          parameter Real k=1/6/4
    "Heat gain if occupied";

  parameter Boolean firstEntryOccupied = true
    "Set to true if first entry in occupancy denotes a changed from unoccupied to occupied";
  parameter Real lightingPower = 0 "Heat released by the lighting per floor area, all day (W/m2)";
  parameter Real lightingRadiantFraction = 0.4 "Radiant share of the lighting heat";
  parameter Real equipmentPower = 0 "Heat released by the equipment per floor area, all day (W/m2)";
  parameter Real equipmentRadiantFraction = 0.4 "Radiant share of the equipment heat";

  Buildings.Controls.SetPoints.OccupancySchedule
                                   occSch2(firstEntryOccupied=firstEntryOccupied,
  occupancy=occupancy)
"Occupancy schedule"
annotation (Placement(transformation(extent={{-66,-22},{-46,-2}})));
      Buildings.Controls.OBC.CDL.Reals.Switch switch2
    annotation (Placement(transformation(extent={{-20,-12},{0,8}})));
      Modelica.Blocks.Math.MatrixGain gai2(K=gain)
    "Gain to convert from occupancy (per person) to radiant, convective and latent heat in [W/m2] "
    annotation (Placement(transformation(extent={{18,-12},{38,8}})));
      extends Modelica.Blocks.Interfaces.MO(
                                         final nout=3);
      Buildings.Controls.OBC.CDL.Reals.Sources.Constant occ2(k=k)
    "Heat gain if occupied in room 2"
    annotation (Placement(transformation(extent={{-66,28},{-46,48}})));
      Buildings.Controls.OBC.CDL.Reals.Sources.Constant zero(k=0)
    "Heat gain if occupied in room 2"
    annotation (Placement(transformation(extent={{-62,-68},{-42,-48}})));
      Modelica.Blocks.Interfaces.RealOutput occupantDensity(unit="1/m2")
        "Occupants per floor area";
      Modelica.Blocks.Interfaces.RealOutput relativeGains[3]
        "Occupancy relative to k (people), machines and lights (none)";
    equation
      occupantDensity = switch2.y;
      relativeGains = {if k > 0 then switch2.y/k else 0, 0, 0};
      connect(
          occSch2.occupied,switch2. u2) annotation (Line(
      points={{-45,-18},{-28,-18},{-28,-2},{-22,-2}},
      color={255,0,255},
      smooth=Smooth.None));
      connect(
          switch2.y,gai2. u[1]) annotation (Line(
      points={{2,-2},{16,-2}},
      color={0,0,127},
      smooth=Smooth.None));
      connect(
          occ2.y,switch2. u1) annotation (Line(points={{-44,38},{-40,38},{-40,6},
          {-22,6}},        color={0,0,127}));
      connect(
          zero.y, switch2.u3)
    annotation (Line(points={{-40,-58},{-22,-58},{-22,-10}}, color={0,0,127}));
  y = gai2.y + {lightingPower*lightingRadiantFraction + equipmentPower*equipmentRadiantFraction,
    lightingPower*(1 - lightingRadiantFraction) + equipmentPower*(1 - equipmentRadiantFraction), 0};
      annotation (Icon(coordinateSystem(preserveAspectRatio=false), graphics={
        Ellipse(extent={{10,70},{-26,34}}, lineColor={28,108,200}),
        Line(points={{-8,34},{-8,-26}}, color={28,108,200}),
        Line(points={{-8,-26},{-48,-68}}, color={28,108,200}),
        Line(points={{-8,-26},{34,-70},{32,-70}}, color={28,108,200}),
        Line(points={{-8,20},{-48,-8}}, color={28,108,200}),
        Line(points={{-8,20},{44,-8}}, color={28,108,200})}),    Diagram(
        coordinateSystem(preserveAspectRatio=false)));
    end SimpleOccupancy;

    model ISO13790
      "Occupancy gains per floor area, split into sensible and latent heat for the ISO 13790 zone"
      extends SimpleOccupancy;
      Modelica.Blocks.Interfaces.RealOutput sensibleGains(unit="W/m2") = y[1] + y[2]
        "Radiant and convective heat gains per floor area";
      Modelica.Blocks.Interfaces.RealOutput latentGains(unit="W/m2") = y[3]
        "Latent heat gains per floor area";
    end ISO13790;
  end Occupancy;

  package Controls
  package BaseClasses
expandable connector DataBus "Signals exchanged by the elements of the network"
      Real F1;
      Real F2;
      Real HDifHor;
      Real HDifHorWeather;
      Real HDirNor;
      Real HDirNorWeather;
      Real HGloHor;
      Real HGloHorWeather;
      Real QConOccupancy_1;
      Real QConOccupancy_2;
      Real QConOccupancy_3;
      Real QConOccupancy_4;
      Real QConOccupancy_5;
      Real QConOccupancy_6;
      Real QRadOccupancy_1;
      Real QRadOccupancy_2;
      Real QRadOccupancy_3;
      Real QRadOccupancy_4;
      Real QRadOccupancy_5;
      Real QRadOccupancy_6;
      Real TBlaSky;
      Real TBlaSkyWeather;
      Real TDryBul;
      Real TDryBulWeather;
      Real TZonBathroom_001;
      Real TZonBedroom_1_001;
      Real TZonBedroom_2_001;
      Real TZonBedroom_3_001;
      Real TZonKitchen_001;
      Real TZonLivingroom_001;
      Real cosZen;
      Real decAng;
      Real lat;
      Real solHouAng;
      Real winDir;
      Real winDirWeather;
      Real winSpe;
      Real winSpeWeather;
      Real yMaxControl_1;
      Real yValve_001;
      Real yValve_002;
      Real yValve_003;
      Real yValve_004;
      Real yValve_005;
      Real yValve_006;
      annotation (
        Icon(coordinateSystem(preserveAspectRatio=true, extent={{-100,-100},{100,100}}), graphics={Rectangle(
              extent={{-20,2},{22,-2}},
              lineColor={255,204,51},
              lineThickness=0.5)}));
    end DataBus;  annotation (
        Icon(graphics={  Rectangle(lineColor = {200, 200, 200}, fillColor = {248, 248, 248},
                fillPattern =                                                                              FillPattern.HorizontalCylinder, extent = {{-100, -100}, {100, 100}}, radius = 25), Rectangle(lineColor = {128, 128, 128}, extent = {{-100, -100}, {100, 100}}, radius = 25), Ellipse(lineColor = {128, 128, 128}, fillColor = {255, 255, 255},
                fillPattern =                                                                                                                                                                                                        FillPattern.Solid, extent = {{-30, -30}, {30, 30}})}));
  end BaseClasses;

    package ventilation

      partial model PartialBoilerControl
        parameter Modelica.Units.SI.Temperature TSup_nominal=80 + 273.15
          "Supply temperature set point: the boiler starts when the tank top drops 1 K below it";
        parameter Modelica.Units.SI.Temperature threshold_outdoor_air_cutoff=15 +
            273.15 "Output true if outdoor air is below heating cut-off limit";
        parameter Modelica.Units.SI.Temperature threshold_to_switch_off_boiler=
            TSup_nominal + 5 "Tank bottom temperature above which the boiler switches off";
        parameter Modelica.Units.SI.TemperatureDifference dTHys(min=0)=0
          "Hysteresis of the tank temperature checks: a check stays true until its temperature falls dTHys below the threshold (0: none, every crossing is an event)";
        Buildings.Controls.OBC.CDL.Reals.GreaterThreshold greThr(t=
        threshold_to_switch_off_boiler, h=dTHys) "Check for temperature at the bottom of the tank"
          annotation (
      Placement(transformation(extent={{-114,-142},{-94,-122}})));
        Buildings.Controls.OBC.CDL.Conversions.BooleanToReal booToReaPum
          "Signal converter for pump" annotation (Placement(transformation(
          extent={{-94,-32},{-114,-12}})));
        Buildings.Controls.OBC.CDL.Reals.Greater lesThr(h=dTHys)
          "Check for temperature at the top of the tank" annotation (
      Placement(transformation(extent={{-114,-80},{-94,-60}})));
        Modelica.Blocks.MathBoolean.Or pumOnSig(nu=3)
          "Signal for pump being on"
          annotation (Placement(transformation(extent={{146,-2},{166,18}})));
        Buildings.Controls.OBC.CDL.Conversions.BooleanToReal booToReaBoi
          "Signal converter for boiler"
          annotation (Placement(transformation(extent={{-94,-2},{-114,18}})));
        Buildings.Controls.OBC.CDL.Reals.Sources.Constant dTThr(k=1)
          "Threshold to switch boiler off" annotation (Placement(
        transformation(extent={{-204,-112},{-184,-92}})));
        Buildings.Controls.OBC.CDL.Reals.Subtract sub1 annotation (Placement(
        transformation(extent={{-164,-88},{-144,-68}})));
        Modelica.Blocks.Logical.LessThreshold lesThrTOut(threshold=
              threshold_outdoor_air_cutoff)
          "Output true if outdoor air is below heating cut-off limit"
          annotation (Placement(transformation(extent={{-114,38},{-94,58}})));
        Buildings.Controls.OBC.CDL.Logical.And and1
          "Logical test to enable pump and subsequently the boiler"
          annotation (Placement(transformation(extent={{-74,38},{-54,58}})));
        Modelica.StateGraph.InitialStep off(nIn=1, nOut=1)
                      "Pump and furnace off"
          annotation (Placement(transformation(extent={{-74,78},{-54,98}})));
        Modelica.StateGraph.TransitionWithSignal T1 "Transition to pump on"
          annotation (Placement(transformation(extent={{-44,78},{-24,98}})));
        Modelica.StateGraph.StepWithSignal pumOn(nIn=1, nOut=1)
                           "Pump on"
          annotation (Placement(transformation(extent={{-14,78},{6,98}})));
        Modelica.StateGraph.Transition T3(enableTimer=true, waitTime=10)
          "Transition to boiler on"
          annotation (Placement(transformation(extent={{16,78},{36,98}})));
        Modelica.StateGraph.StepWithSignal boiOn(nIn=1, nOut=1)
                           "Boiler on"
          annotation (Placement(transformation(extent={{46,78},{66,98}})));
        Modelica.StateGraph.TransitionWithSignal T2
          "Transition that switches boiler off"
          annotation (Placement(transformation(extent={{76,78},{96,98}})));
        Modelica.StateGraph.StepWithSignal pumOn2(nIn=1, nOut=1)
                            "Pump on"
          annotation (Placement(transformation(extent={{106,78},{126,98}})));
        Modelica.StateGraph.Transition T4(enableTimer=true, waitTime=10)
          "Transition to boiler on"
          annotation (Placement(transformation(extent={{136,78},{156,98}})));
        inner Modelica.StateGraph.StateGraphRoot stateGraphRoot
          "Root of the state graph" annotation (Placement(transformation(
          extent={{-134,98},{-114,118}})));
        Buildings.Controls.OBC.CDL.Reals.Sources.Constant dTThr1(k=
              TSup_nominal) "Supply temperature set point"
          annotation (Placement(
        transformation(extent={{-208,-22},{-188,-2}})));
      equation
        connect(
          booToReaPum.u, pumOnSig.y)
                     annotation (Line(
      points={{-92,-22},{176,-22},{176,8},{167.5,8}},
      color={255,0,255},
      smooth=Smooth.None));
        connect(
          sub1.y, lesThr.u2)
             annotation (Line(
      points={{-142,-78},{-116,-78}},
      color={0,0,127},
      smooth=Smooth.None));
        connect(
          dTThr.y, sub1.u2)
            annotation (Line(
      points={{-182,-102},{-174,-102},{-174,-84},{-166,-84}},
      color={0,0,127},
      smooth=Smooth.None));
        connect(
          lesThr.y, and1.u2)
             annotation (Line(
      points={{-92,-70},{-84,-70},{-84,40},{-76,40}},
      color={255,0,255},
      smooth=Smooth.None));
        connect(
          lesThrTOut.y, and1.u1)
                 annotation (Line(
      points={{-93,48},{-76,48}},
      color={255,0,255},
      smooth=Smooth.None));
        connect(
          and1.y, T1.condition)
                annotation (Line(points={{-52,48},{-44,48},{-44,42},{-36,
          42},{-36,58},{-34,58},{-34,76}}, color={255,0,255}));
        connect(
          greThr.y, T2.condition)
                  annotation (Line(points={{-92,-132},{86,-132},{86,76}},
        color={255,0,255}));
        connect(
          boiOn.active, booToReaBoi.u)
                       annotation (Line(points={{56,77},{56,8},{-92,8}},
        color={255,0,255}));
        connect(
          pumOn2.active, pumOnSig.u[1])
                        annotation (Line(points={{116,77},{116,12.6667},{146,12.6667}},
           color={255,0,255}));
        connect(
          boiOn.active, pumOnSig.u[2])
                       annotation (Line(points={{56,77},{56,8},{146,8}},
        color={255,0,255}));
        connect(
          pumOn.active, pumOnSig.u[3])
                       annotation (Line(points={{-4,77},{-4,3.33333},{146,3.33333}},
                         color={255,0,255}));
        connect(
          off.outPort[1], T1.inPort)
          annotation (Line(points={{-53.5,88},{-38,88}}, color={0,0,0}));
        connect(
          T1.outPort, pumOn.inPort[1])
          annotation (Line(points={{-32.5,88},{-15,88}}, color={0,0,0}));
        connect(
          pumOn.outPort[1], T3.inPort)
                       annotation (Line(points={{6.5,88},{22,88}},
                     color={0,0,0}));
        connect(
          T3.outPort, boiOn.inPort[1])
          annotation (Line(points={{27.5,88},{45,88}}, color={0,0,0}));
        connect(
          boiOn.outPort[1], T2.inPort)
          annotation (Line(points={{66.5,88},{82,88}}, color={0,0,0}));
        connect(
          T2.outPort, pumOn2.inPort[1])
          annotation (Line(points={{87.5,88},{105,88}}, color={0,0,0}));
        connect(
          pumOn2.outPort[1], T4.inPort)
          annotation (Line(points={{126.5,88},{142,88}}, color={0,0,0}));
        connect(
          T4.outPort, off.inPort[1])
                     annotation (Line(points={{147.5,88},{166,88},{166,118},
          {-94,118},{-94,88},{-75,88}},
                                color={0,0,0}));
        connect(dTThr1.y, lesThr.u1)
                       annotation (Line(points={{-186,-12},{-124,-12},{
          -124,-70},{-116,-70}}, color={0,0,127}));
        annotation (Icon(coordinateSystem(preserveAspectRatio=false, extent={
            {-260,-180},{260,160}})), Diagram(coordinateSystem(
          preserveAspectRatio=false, extent={{-260,-180},{260,160}})));
      end PartialBoilerControl;

    end ventilation;
  annotation (
      Icon(graphics={  Rectangle(lineColor = {200, 200, 200}, fillColor = {248, 248, 248},
              fillPattern =                                                                              FillPattern.HorizontalCylinder, extent = {{-100, -100}, {100, 100}}, radius = 25), Rectangle(lineColor = {200, 200, 200}, fillColor = {248, 248, 248},
              fillPattern =                                                                                                                                                                                                        FillPattern.HorizontalCylinder, extent = {{-100, -100}, {100, 100}}, radius = 25), Rectangle(lineColor = {128, 128, 128}, extent = {{-100, -100}, {100, 100}}, radius = 25), Rectangle(origin = {0, 35.1488}, fillColor = {255, 255, 255}, extent = {{-30, -20.1488}, {30, 20.1488}}), Rectangle(origin = {0, -34.8512}, fillColor = {255, 255, 255}, extent = {{-30, -20.1488}, {30, 20.1488}}), Line(origin = {-51.25, 0}, points = {{21.25, -35}, {-13.75, -35}, {-13.75, 35}, {6.25, 35}}), Polygon(origin = {-40, 35}, pattern = LinePattern.None,
              fillPattern =                                                                                                                                                                                                        FillPattern.Solid, points = {{10, 0}, {-5, 5}, {-5, -5}, {10, 0}}), Line(origin = {51.25, 0}, points = {{-21.25, 35}, {13.75, 35}, {13.75, -35}, {-6.25, -35}}), Polygon(origin = {40, -35}, pattern = LinePattern.None,
              fillPattern =                                                                                                                                                                                                        FillPattern.Solid, points = {{-10, 0}, {5, 5}, {5, -5}, {-10, 0}})}));
  end Controls;

  package Fluid
  package Boilers
partial model PartialBoilerWithoutStorage
  replaceable package MediumW = Modelica.Media.Interfaces.PartialMedium
      "Medium model" annotation (choicesAllMatching=true);
  extends Buildings.Fluid.Interfaces.PartialTwoPort(
                                            redeclare package Medium = MediumW);
parameter Boolean useStorageTank = false "Use storage tank"annotation(Dialog(tab="Storage tank", group="Properties"));
      parameter Modelica.Units.SI.Temperature TSet=323.15;
   parameter Modelica.Units.SI.Temperature TSouSet=278.15;
   parameter Integer modusValue=1;

  parameter Buildings.Fluid.HeatPumps.Data.EquationFitReversible.EnergyPlus
                                                          per
   "Reverse heat pump performance data"
   annotation (Placement(transformation(extent={{-90,76},{-70,96}})));
  parameter Real a[:]={0.9} "Coefficients for efficiency curve";
  parameter Buildings.Fluid.Types.EfficiencyCurves effCur=Buildings.Fluid.Types.EfficiencyCurves.Constant
    "Curve used to compute the efficiency";
  parameter Modelica.Units.SI.Temperature T_nominal=353.15
    "Temperature used to compute nominal efficiency (only used if efficiency curve depends on temperature)"
    annotation (Dialog(enable=(effCur == Buildings.Fluid.Types.EfficiencyCurves.QuadraticLinear)));
  parameter Modelica.Units.SI.Temperature TempSet=353.15;

  parameter Buildings.Fluid.Data.Fuels.Generic fue "Fuel type"
    annotation (choicesAllMatching=true);

  parameter Modelica.Units.SI.Power Q_flow_nominal "Nominal heating power";
  parameter Boolean linearizeFlowResistance=false
    "= true, use linear relation between m_flow and dp for any flow rate"
    annotation (Dialog(enable=computeFlowResistance,
       tab="Flow resistance"));
  parameter Modelica.Units.SI.PressureDifference dp_nominal(min=0, displayUnit=
"Pa") "Pressure difference" annotation (Dialog(group="Nominal condition"));
parameter Modelica.Units.SI.Pressure dp[:](each displayUnit="Pa")=(3000 + 2000)*{2,1} "Pressure";
parameter Real V_flow[:] = 0.001/1000*{0.5,1};
  parameter Real deltaM=0.1
    "Fraction of nominal flow rate where flow transitions to laminar";
parameter Modelica.Units.SI.MassFlowRate nominal_mass_flow_rate_boiler;
parameter Modelica.Units.SI.MassFlowRate nominal_mass_flow_radiator_loop;
  parameter Boolean show_T=false;

  parameter Modelica.Units.SI.Volume VTan "Tank volume";
  parameter Modelica.Units.SI.Length hTan "Height of tank (without insulation)";
  parameter Modelica.Units.SI.Length dIns "Thickness of insulation";
  parameter Modelica.Units.SI.ThermalConductivity kIns=0.04
    "Specific heat conductivity of insulation";
  parameter Integer nSeg(min=2) = 2 "Number of volume segments";
  parameter Modelica.Units.SI.ThermalConductance UA=1E-4*Q_flow_nominal
    "Heat loss conductance of the boiler to its room, 0.5 % of the nominal power at 50 K (BoilerPolynomial of Buildings 13 subtracts this loss twice from the water)";
  parameter Modelica.Units.SI.Volume VWat=1.5E-6*Q_flow_nominal "Water volume of the boiler";
  parameter Modelica.Units.SI.Mass mDry=1.5E-3*Q_flow_nominal "Dry mass of the boiler lumped to its water";
  parameter Modelica.Units.SI.Temperature TAmbient=288.15 "Temperature of the room around the boiler and the tank";
  parameter Modelica.Units.SI.Temperature T_start=293.15 "Initial temperature of the boiler and the tank water";

  Buildings.Fluid.Boilers.BoilerPolynomial boi(
    a=a,
    effCur=effCur,
    redeclare package Medium = MediumW,
    Q_flow_nominal=Q_flow_nominal,
    m_flow_nominal=nominal_mass_flow_rate_boiler,
    fue=fue,
    dp_nominal=dp_nominal,
    UA=UA,
    VWat=VWat,
    mDry=mDry,
    T_nominal=T_nominal,
    deltaM=deltaM,
    linearizeFlowResistance=linearizeFlowResistance,
    energyDynamics=Modelica.Fluid.Types.Dynamics.FixedInitial,
    T_start=T_start) "Boiler"
    annotation (Placement(transformation(extent={{-24,-10},{-4,10}})));
  Buildings.HeatTransfer.Sources.FixedTemperature TAmb(T=TAmbient)
    "Ambient temperature in boiler room"
    annotation (Placement(transformation(extent={{20,60},{40,80}})));
  Buildings.Fluid.Sources.Boundary_pT bou(nPorts=1, redeclare package Medium =
MediumW) "Fixed boundary condition, needed to provide a pressure in the system"
    annotation (Placement(transformation(extent={{-74,68},{-54,88}})));
        Buildings.Fluid.Sensors.TemperatureTwoPort TSupply(tau=0, redeclare package
      Medium = MediumW, m_flow_nominal=nominal_mass_flow_rate_boiler)
    "Radiator" annotation (Placement(transformation(
        origin={26,-1},
        extent={{-10,-10},{10,10}},
        rotation=0)));
  Modelica.Blocks.Sources.RealExpression QFue(y=boi.QFue_flow) "Fuel power, on the heating value of the fuel record";
  Modelica.Blocks.Sources.RealExpression QHea(y=boi.QWat_flow) "Heat transferred to the water";
  Modelica.Blocks.Continuous.Integrator EFue(k=1/3.6E6) "Fuel energy [kWh]";
  Modelica.Blocks.Continuous.Integrator EHea(k=1/3.6E6) "Heat transferred to the water [kWh]";
  Modelica.Blocks.Logical.GreaterThreshold hasDem(threshold=0.5) "A room needs heat";
  Modelica.Blocks.Logical.Switch yBoi "Boiler firing rate, zero without heat demand";
  Modelica.Blocks.Sources.Constant zer(k=0);
      IDEAS.Controls.Continuous.LimPID conPID(controllerType=Modelica.Blocks.Types.SimpleController.P)
                                              annotation (Placement(
            transformation(extent={{-20,60},{0,80}})));
  Modelica.Blocks.Sources.RealExpression realExpression(y=TempSet)
    annotation (Placement(transformation(extent={{-90,40},{-70,60}})));
Modelica.Blocks.Sources.RealExpression realExpression1(y=boi.VFue_flow)
annotation (Placement(transformation(extent={{-80,-50},{-60,-30}})));
Modelica.Blocks.Continuous.Integrator GasUsage annotation (
Placement(transformation(extent={{-32,-50},{-12,-30}})));
        Buildings.Fluid.Sensors.TemperatureTwoPort TReturn(tau=0, redeclare package
      Medium = MediumW, m_flow_nominal=nominal_mass_flow_rate_boiler)
    "Radiator" annotation (Placement(transformation(
        origin={-76,1},
        extent={{-10,-10},{10,10}},
        rotation=0)));
  Buildings.Fluid.Sensors.VolumeFlowRate senVolFlo(redeclare package Medium =
        MediumW, m_flow_nominal=nominal_mass_flow_rate_boiler)
    annotation (Placement(transformation(extent={{50,-12},{70,8}})));
      Modelica.Blocks.Routing.RealPassThrough pumpDemandSignal
    annotation (Placement(transformation(extent={{-86,-120},{-60,-94}})));
equation
  connect(
  TAmb.port, boi.heatPort)
           annotation (Line(
      points={{40,70},{44,70},{44,28},{-14,28},{-14,7.2}},
      color={191,0,0},
      smooth=Smooth.None));
  connect(
  bou.ports[1], boi.port_a)
            annotation (Line(
      points={{-54,78},{-50,78},{-50,0},{-24,0}},
      color={0,127,255},
      smooth=Smooth.None));
  connect(boi.port_b, TSupply.port_a) annotation (Line(points={{-4,0},{14,0},{14,
          -1},{16,-1}}, color={0,127,255}));
      connect(boi.T, conPID.u_m) annotation (Line(points={{-3,8},{-2,8},{-2,42},
          {-10,42},{-10,58}},                  color={0,0,127}));
  connect(QFue.y, EFue.u);
  connect(QHea.y, EHea.u);
  connect(pumpDemandSignal.y, hasDem.u);
  connect(hasDem.y, yBoi.u2);
  connect(conPID.y, yBoi.u1);
  connect(zer.y, yBoi.u3);
      connect(yBoi.y, boi.y) annotation (Line(points={{1,70},{6,70},{6,24},{-26,
          24},{-26,8}},                             color={0,0,127}));
  connect(realExpression.y, conPID.u_s) annotation (Line(points={{-69,50},{-32,50},
          {-32,70},{-22,70}}, color={0,0,127}));
  connect(realExpression1.y, GasUsage.u)
    annotation (Line(points={{-59,-40},{-34,-40}}, color={0,0,127}));
  connect(port_a, TReturn.port_a) annotation (Line(points={{-100,0},{-93,0},{-93,
          1},{-86,1}}, color={0,127,255}));
  connect(TReturn.port_b, boi.port_a) annotation (Line(points={{-66,1},{-45,1},{
          -45,0},{-24,0}}, color={0,127,255}));
  connect(TSupply.port_b, senVolFlo.port_a) annotation (Line(points={{36,-1},{43,
          -1},{43,-2},{50,-2}}, color={0,127,255}));
  connect(senVolFlo.port_b, port_b) annotation (Line(points={{70,-2},{86,-1},{86,
          0},{100,0}}, color={0,127,255}));
  annotation (Icon(coordinateSystem(extent={{-100,-120},{100,100}}), graphics={
Rectangle(fillPattern=FillPattern.Solid, extent={{-80,80},{80,-80}}),
Rectangle(
  fillColor={255,255,255},
          fillPattern=FillPattern.Solid,
          extent={{-68,70},{70,-70}}),
        Polygon(
          lineColor={0,0,255},
          fillColor={0,0,255},
          fillPattern=FillPattern.Solid,
          points={{-68,18},{-68,18},{-54,32},{-28,16},{0,30},{26,16},{46,32},{70,
              18},{70,18},{70,-70},{70,-70},{-68,-70},{-68,-70},{-68,18}},
          smooth=Smooth.Bezier)}), Diagram(coordinateSystem(extent={{-100,-120},
            {100,100}})));
end PartialBoilerWithoutStorage;


    partial model PartialBoilerWithStorage
      replaceable package MediumW = Modelica.Media.Interfaces.PartialMedium
          "Medium model" annotation (choicesAllMatching=true);
      extends Buildings.Fluid.Interfaces.PartialTwoPort(
                                                redeclare package Medium = MediumW);
parameter Boolean useStorageTank = false "Use storage tank"annotation(Dialog(tab="Storage tank", group="Properties"));
      parameter Modelica.Units.SI.Temperature TSet=323.15;
   parameter Modelica.Units.SI.Temperature TSouSet=278.15;
   parameter Integer modusValue=1;

  parameter Buildings.Fluid.HeatPumps.Data.EquationFitReversible.EnergyPlus
                                                          per
   "Reverse heat pump performance data"
   annotation (Placement(transformation(extent={{-90,76},{-70,96}})));
      parameter Real a[:]={0.9} "Coefficients for efficiency curve";
      parameter Buildings.Fluid.Types.EfficiencyCurves effCur=Buildings.Fluid.Types.EfficiencyCurves.Constant
        "Curve used to compute the efficiency";
      parameter Modelica.Units.SI.Temperature T_nominal=353.15
        "Temperature used to compute nominal efficiency (only used if efficiency curve depends on temperature)"
        annotation (Dialog(enable=(effCur == Buildings.Fluid.Types.EfficiencyCurves.QuadraticLinear)));

      parameter Buildings.Fluid.Data.Fuels.Generic fue "Fuel type"
        annotation (choicesAllMatching=true);

      parameter Modelica.Units.SI.Power Q_flow_nominal "Nominal heating power";
      parameter Boolean linearizeFlowResistance=false
        "= true, use linear relation between m_flow and dp for any flow rate"
        annotation (Dialog(enable=computeFlowResistance,
           tab="Flow resistance"));
      parameter Modelica.Units.SI.PressureDifference dp_nominal(min=0, displayUnit=
    "Pa") "Pressure difference" annotation (Dialog(group="Nominal condition"));
    parameter Modelica.Units.SI.Pressure dp[:]=(3000 + 2000)*{2,1} "Pressure";
    parameter Real V_flow[:] = 0.001/1000*{0.5,1};
      parameter Real deltaM=0.1
        "Fraction of nominal flow rate where flow transitions to laminar";
    parameter Modelica.Units.SI.MassFlowRate nominal_mass_flow_rate_boiler;
    parameter Modelica.Units.SI.MassFlowRate nominal_mass_flow_radiator_loop;
      parameter Boolean show_T=false;

      parameter Modelica.Units.SI.Volume VTan "Tank volume";
      parameter Modelica.Units.SI.Length hTan "Height of tank (without insulation)";
      parameter Modelica.Units.SI.Length dIns "Thickness of insulation";
      parameter Modelica.Units.SI.ThermalConductivity kIns=0.04
        "Specific heat conductivity of insulation";
      parameter Integer nSeg(min=2) = 2 "Number of volume segments";
      parameter Modelica.Units.SI.ThermalConductance UA=1E-4*Q_flow_nominal
    "Heat loss conductance of the boiler to its room, 0.5 % of the nominal power at 50 K (BoilerPolynomial of Buildings 13 subtracts this loss twice from the water)";
      parameter Modelica.Units.SI.Volume VWat=1.5E-6*Q_flow_nominal "Water volume of the boiler";
      parameter Modelica.Units.SI.Mass mDry=1.5E-3*Q_flow_nominal "Dry mass of the boiler lumped to its water";
      parameter Modelica.Units.SI.Temperature TAmbient=288.15 "Temperature of the room around the boiler and the tank";
      parameter Modelica.Units.SI.Temperature T_start=293.15 "Initial temperature of the boiler and the tank water";

      Buildings.Fluid.Movers.SpeedControlled_y pumBoi(use_riseTime=false, 
        redeclare package Medium = MediumW,
    per(pressure(V_flow=V_flow, dp=dp)),
        energyDynamics=Modelica.Fluid.Types.Dynamics.SteadyState)
        "Pump for boiler circuit" annotation (Placement(transformation(extent={{-10,
        -10},{10,10}}, origin={-8,10})));

      Buildings.Fluid.Boilers.BoilerPolynomial boi(
        a=a,
        effCur=effCur,
        redeclare package Medium = MediumW,
        Q_flow_nominal=Q_flow_nominal,
        m_flow_nominal=nominal_mass_flow_rate_boiler,
        fue=fue,
        dp_nominal=dp_nominal,
        UA=UA,
        VWat=VWat,
        mDry=mDry,
        T_nominal=T_nominal,
        deltaM=deltaM,
        linearizeFlowResistance=linearizeFlowResistance,
        energyDynamics=Modelica.Fluid.Types.Dynamics.FixedInitial,
        T_start=T_start) "Boiler"
        annotation (Placement(transformation(extent={{-74,0},{-54,20}})));
      Buildings.HeatTransfer.Sources.FixedTemperature TAmb(T=TAmbient)
        "Ambient temperature in boiler room"
        annotation (Placement(transformation(extent={{-14,74},{6,94}})));
      Buildings.Fluid.Storage.StratifiedEnhanced tan1(
        m_flow_nominal=nominal_mass_flow_radiator_loop,
        dIns=dIns,
        kIns=kIns,
        T_start=T_start,
        redeclare package Medium = MediumW,
        hTan=hTan,
        nSeg=nSeg,
        show_T=true,
        VTan=VTan,
        energyDynamics=Modelica.Fluid.Types.Dynamics.FixedInitial) "Storage tank"
        annotation (Placement(transformation(extent={{12,-72},{52,-32}})));
      Modelica.Thermal.HeatTransfer.Sensors.TemperatureSensor tanTemBot
        "Tank temperature"
        annotation (Placement(transformation(extent={{68,-66},{88,-46}})));
      Modelica.Thermal.HeatTransfer.Sensors.TemperatureSensor tanTemTop
        "Tank temperature"
        annotation (Placement(transformation(extent={{68,-34},{88,-14}})));
      Buildings.Fluid.Sources.Boundary_pT bou(nPorts=1, redeclare package
            Medium =
    MediumW) "Fixed boundary condition, needed to provide a pressure in the system"
        annotation (Placement(transformation(extent={{-74,68},{-54,88}})));
      Buildings.Fluid.FixedResistances.Junction splVal3(
        dp_nominal={0,0,0},
        m_flow_nominal=nominal_mass_flow_rate_boiler*{-1,-1,1},
        redeclare package Medium = MediumW,
        energyDynamics=Modelica.Fluid.Types.Dynamics.SteadyState) "Flow splitter"
        annotation (Placement(transformation(
    extent={{10,-10},{-10,10}},
    rotation=180,
    origin={30,-98})));
      Buildings.Fluid.FixedResistances.Junction splVal4(
        dp_nominal={0,0,0},
        m_flow_nominal=nominal_mass_flow_rate_boiler*{1,1,-1},
        redeclare package Medium = MediumW,
        energyDynamics=Modelica.Fluid.Types.Dynamics.SteadyState) "Flow splitter"
        annotation (Placement(transformation(
    extent={{10,10},{-10,-10}},
    rotation=180,
    origin={32,10})));
            Buildings.Fluid.Sensors.TemperatureTwoPort temperature_sensor1(tau=0, 
          redeclare package Medium = MediumW, m_flow_nominal=nominal_mass_flow_rate_boiler)
                                          "Radiator"  annotation (
        Placement(transformation(origin={-36,11},
        extent = {{-10, -10}, {10, 10}},
            rotation=0)));
            Buildings.Fluid.Sensors.TemperatureTwoPort temperature_sensor2(tau=0, 
          redeclare package Medium = MediumW, m_flow_nominal=nominal_mass_flow_rate_boiler)
                                          "Radiator"  annotation (
        Placement(transformation(origin={66,-85},
        extent = {{-10, -10}, {10, 10}},
            rotation=0)));
            Buildings.Fluid.Sensors.TemperatureTwoPort temperature_sensor3(tau=0, 
          redeclare package Medium = MediumW, m_flow_nominal=nominal_mass_flow_rate_boiler)
                                          "Radiator"  annotation (
        Placement(transformation(origin={32,-16.5},
        extent={{-8.5,-8},{8.5,8}},
            rotation=-90)));
            Buildings.Fluid.Sensors.TemperatureTwoPort temperature_sensor4(tau=0, 
          redeclare package Medium = MediumW, m_flow_nominal=nominal_mass_flow_rate_boiler)
                                          "Radiator"  annotation (
        Placement(transformation(origin={-34,-97},
        extent = {{-10, -10}, {10, 10}},
            rotation=0)));
      Buildings.Fluid.Sensors.MassFlowRate senMasFlo1(redeclare package Medium =
            MediumW)
        annotation (Placement(transformation(extent={{10,-10},{-10,10}},
            rotation=90,
            origin={46,30})));
      Buildings.Fluid.Sensors.MassFlowRate senMasFlo2(redeclare package Medium =
            MediumW)
        annotation (Placement(transformation(extent={{-10,-10},{10,10}},
            rotation=90,
            origin={-78,-46})));
      Buildings.Fluid.Sensors.MassFlowRate senMasFlo3(redeclare package Medium =
            MediumW)
        annotation (Placement(transformation(extent={{-6,-7},{6,7}},
            rotation=0,
            origin={13,10})));
      Buildings.Fluid.Sensors.MassFlowRate senMasFlo4(redeclare package Medium =
            MediumW)
        annotation (Placement(transformation(extent={{-10,-10},{10,10}},
            rotation=0,
            origin={94,-86})));
      Modelica.Blocks.Sources.RealExpression fuelVolumeFlow(y=boi.VFue_flow)
        "Fuel volume flow rate of the boiler [m3/s]"
        annotation (Placement(transformation(extent={{-70,-22},{-58,-10}})));
      Modelica.Blocks.Continuous.Integrator GasUsage(y(unit="m3"))
        "Fuel volume consumed [m3]"
        annotation (Placement(transformation(extent={{-46,-26},{-30,-10}})));
  Modelica.Blocks.Sources.RealExpression QFue(y=boi.QFue_flow) "Fuel power, on the heating value of the fuel record";
  Modelica.Blocks.Sources.RealExpression QHea(y=boi.QWat_flow) "Heat transferred to the water";
  Modelica.Blocks.Continuous.Integrator EFue(k=1/3.6E6) "Fuel energy [kWh]";
  Modelica.Blocks.Continuous.Integrator EHea(k=1/3.6E6) "Heat transferred to the water [kWh]";
      Modelica.Blocks.Routing.RealPassThrough Boiy
        annotation (Placement(transformation(extent={{-122,36},{-104,54}})));
    equation
  connect(QFue.y, EFue.u);
  connect(QHea.y, EHea.u);

      connect(
      TAmb.port, boi.heatPort)
               annotation (Line(
          points={{6,84},{20,84},{20,30},{-64,30},{-64,17.2}},
          color={191,0,0},
          smooth=Smooth.None));
      connect(
      tan1.heaPorVol[1], tanTemTop.port)
                         annotation (Line(
          points={{32,-52.6},{32,-52},{64,-52},{64,-24},{68,-24}},
          color={191,0,0},
          smooth=Smooth.None));
      connect(
      tanTemBot.port, tan1.heaPorVol[tan1.nSeg])
                                 annotation (Line(
          points={{68,-56},{56,-56},{56,-52},{32,-52}},
          color={191,0,0},
          smooth=Smooth.None));
      connect(
      tan1.heaPorTop, TAmb.port)
                 annotation (Line(
          points={{36,-37.2},{62,-37.2},{62,84},{6,84}},
          color={191,0,0},
          smooth=Smooth.None));
      connect(
      TAmb.port, tan1.heaPorSid)
                 annotation (Line(
          points={{6,84},{62,84},{62,-50},{54,-50},{54,-52},{43.2,-52}},
          color={191,0,0},
          smooth=Smooth.None));
      connect(
      TAmb.port, tan1.heaPorBot)
                 annotation (Line(
          points={{6,84},{62,84},{62,-50},{54,-50},{54,-52},{8,-52},{8,-80},{36,-80},
              {36,-66.8}},
          color={191,0,0},
          smooth=Smooth.None));
      connect(
      bou.ports[1], boi.port_a)
                annotation (Line(
          points={{-54,78},{-48,78},{-48,32},{-80,32},{-80,10},{-74,10}},
          color={0,127,255},
          smooth=Smooth.None));
      connect(
      tan1.port_b, splVal3.port_3) annotation (Line(points={{32,-72},{32,-84},{30,-84},
              {30,-88}}, color={0,127,255}));
      connect(boi.port_b, temperature_sensor1.port_a) annotation (Line(points={{-54,
              10},{-50,10},{-50,11},{-46,11}}, color={0,127,255}));
      connect(temperature_sensor1.port_b, pumBoi.port_a) annotation (Line(points={{-26,11},
              {-23,11},{-23,10},{-18,10}},     color={0,127,255}));
      connect(splVal3.port_2, temperature_sensor2.port_b) annotation (Line(points={{40,-98},
              {52,-98},{52,-85},{56,-85}},         color={0,127,255}));
      connect(splVal4.port_3, temperature_sensor3.port_a)
        annotation (Line(points={{32,0},{32,-8}}, color={0,127,255}));
      connect(temperature_sensor3.port_b, tan1.port_a)
        annotation (Line(points={{32,-25},{32,-32}}, color={0,127,255}));
      connect(splVal3.port_1, temperature_sensor4.port_a) annotation (Line(points={{20,-98},
              {18,-97},{-24,-97}},                 color={0,127,255}));
      connect(senMasFlo1.port_a, splVal4.port_2) annotation (Line(points={{46,20},{46,
              16},{42,16},{42,10}}, color={0,127,255}));
      connect(boi.port_a, senMasFlo2.port_b)
        annotation (Line(points={{-74,10},{-78,10},{-78,-36}}, color={0,127,255}));
      connect(temperature_sensor4.port_b, senMasFlo2.port_a) annotation (Line(
            points={{-44,-97},{-44,-98},{-78,-98},{-78,-56}}, color={0,127,255}));
      connect(splVal4.port_1, senMasFlo3.port_b)
        annotation (Line(points={{22,10},{19,10}}, color={0,127,255}));
      connect(senMasFlo3.port_a, pumBoi.port_b)
        annotation (Line(points={{7,10},{2,10}}, color={0,127,255}));
      connect(temperature_sensor2.port_a, senMasFlo4.port_b) annotation (Line(
            points={{76,-85},{80,-85},{80,-86},{84,-86}}, color={0,127,255}));
      connect(senMasFlo1.port_b, port_b) annotation (Line(points={{46,40},{46,44},{86,
              44},{86,0},{100,0}}, color={0,127,255}));
      connect(port_a, senMasFlo4.port_a) annotation (Line(points={{-100,0},{-84,0},{
              -84,-32},{-96,-32},{-96,-114},{110,-114},{110,-86},{104,-86}}, color={
              0,127,255}));
      connect(fuelVolumeFlow.y, GasUsage.u) annotation (Line(points={{-57.4,-16},{-54,-16},{
              -54,-18},{-47.6,-18}}, color={0,0,127}));
      connect(Boiy.y, boi.y) annotation (Line(points={{-103.1,45},{-84,45},{-84,18},
              {-76,18}}, color={0,0,127}));
      annotation (Icon(coordinateSystem(extent={{-100,-120},{100,100}}), graphics={
    Rectangle(fillPattern=FillPattern.Solid, extent={{-80,80},{80,-80}}),
    Rectangle(
      fillColor={255,255,255},
              fillPattern=FillPattern.Solid,
              extent={{-68,70},{70,-70}}),
            Polygon(
              lineColor={0,0,255},
              fillColor={0,0,255},
              fillPattern=FillPattern.Solid,
              points={{-68,18},{-68,18},{-54,32},{-28,16},{0,30},{26,16},{46,32},{70,
                  18},{70,18},{70,-70},{70,-70},{-68,-70},{-68,-70},{-68,18}},
              smooth=Smooth.Bezier)}), Diagram(coordinateSystem(extent={{-100,-120},
                {100,100}})));
    end PartialBoilerWithStorage;

    partial model PartialWaterWaterHeatPump
        replaceable package MediumW = Modelica.Media.Interfaces.PartialMedium
      "Medium model" annotation (choicesAllMatching=true);
  extends Buildings.Fluid.Interfaces.PartialTwoPort(
                                            redeclare package Medium = MediumW);



parameter Boolean useStorageTank = false "Use storage tank"annotation(Dialog(tab="Storage tank", group="Properties"));
      parameter Modelica.Units.SI.Temperature TSet=323.15;
   parameter Modelica.Units.SI.Temperature TSouSet=278.15;
   parameter Integer modusValue=1;

  parameter Buildings.Fluid.HeatPumps.Data.EquationFitReversible.EnergyPlus
                                                          per
   "Reverse heat pump performance data"
   annotation (Placement(transformation(extent={{-90,76},{-70,96}})));

  parameter Real a[:]={0.9} "Coefficients for efficiency curve";
  parameter Buildings.Fluid.Types.EfficiencyCurves effCur=Buildings.Fluid.Types.EfficiencyCurves.Constant
    "Curve used to compute the efficiency";
  parameter Modelica.Units.SI.Temperature T_nominal=353.15
    "Temperature used to compute nominal efficiency (only used if efficiency curve depends on temperature)"
    annotation (Dialog(enable=(effCur == Buildings.Fluid.Types.EfficiencyCurves.QuadraticLinear)));

  parameter Buildings.Fluid.Data.Fuels.Generic fue "Fuel type"
    annotation (choicesAllMatching=true);

  parameter Modelica.Units.SI.Power Q_flow_nominal "Nominal heating power";
  parameter Boolean linearizeFlowResistance=false
    "= true, use linear relation between m_flow and dp for any flow rate"
    annotation (Dialog(enable=computeFlowResistance,
       tab="Flow resistance"));
  parameter Modelica.Units.SI.PressureDifference dp_nominal(min=0, displayUnit=
"Pa") "Pressure difference" annotation (Dialog(group="Nominal condition"));
parameter Modelica.Units.SI.Pressure dp[:]=(3000 + 2000)*{2,1} "Pressure";
parameter Real V_flow[:] = 0.001/1000*{0.5,1};
  parameter Real deltaM=0.1
    "Fraction of nominal flow rate where flow transitions to laminar";
parameter Modelica.Units.SI.MassFlowRate nominal_mass_flow_rate_boiler;
parameter Modelica.Units.SI.MassFlowRate nominal_mass_flow_radiator_loop;
  parameter Boolean show_T=false;

  parameter Modelica.Units.SI.Volume VTan "Tank volume";
  parameter Modelica.Units.SI.Length hTan "Height of tank (without insulation)";
  parameter Modelica.Units.SI.Length dIns "Thickness of insulation";
  parameter Modelica.Units.SI.ThermalConductivity kIns=0.04
    "Specific heat conductivity of insulation";
  parameter Integer nSeg(min=2) = 2 "Number of volume segments";
  parameter Modelica.Units.SI.ThermalConductance UA=1E-4*Q_flow_nominal
    "Heat loss conductance of the boiler to its room, 0.5 % of the nominal power at 50 K (BoilerPolynomial of Buildings 13 subtracts this loss twice from the water)";
  parameter Modelica.Units.SI.Volume VWat=1.5E-6*Q_flow_nominal "Water volume of the boiler";
  parameter Modelica.Units.SI.Mass mDry=1.5E-3*Q_flow_nominal "Dry mass of the boiler lumped to its water";
  parameter Modelica.Units.SI.Temperature TAmbient=288.15 "Temperature of the room around the boiler and the tank";
  parameter Modelica.Units.SI.Temperature T_start=293.15 "Initial temperature of the boiler and the tank water";



  parameter Modelica.Units.SI.MassFlowRate mSou_flow_nominal=per.hea.mSou_flow
    "Source heat exchanger nominal mass flow rate";
  parameter Modelica.Units.SI.MassFlowRate mLoa_flow_nominal=per.hea.mLoa_flow
    "Load heat exchanger nominal mass flow rate";
  Buildings.Fluid.HeatPumps.EquationFitReversible heaPum(
    redeclare package Medium1 = MediumW,
    redeclare package Medium2 = MediumW,
    energyDynamics=Modelica.Fluid.Types.Dynamics.FixedInitial,
    T1_start=281.4,
    per=per)
   "Water to Water heat pump"
   annotation (Placement(transformation(extent={{6,-8},{26,12}})));
  Buildings.Fluid.Sources.MassFlowSource_T
                           souPum(
    redeclare package Medium = MediumW,
    m_flow=mSou_flow_nominal,
    nPorts=1,
    use_T_in=true)
   "Source side water pump"
   annotation (Placement(transformation(
      extent={{-10,-10},{10,10}},
      rotation=180,
      origin={52,-62})));
  Modelica.Fluid.Sources.FixedBoundary loaVol(redeclare package Medium =
        MediumW, nPorts=1)
   "Volume for the load side"
   annotation (Placement(transformation(extent={{-30,-46},{-50,-26}})));
  Modelica.Fluid.Sources.FixedBoundary souVol(redeclare package Medium =
        MediumW, nPorts=1)
   "Volume for source side"
   annotation (Placement(transformation(extent={{-50,-74},{-30,-54}})));
  Modelica.Blocks.Sources.IntegerExpression modus(y=modusValue)
    annotation (Placement(transformation(extent={{-8,58},{12,78}})));
  Modelica.Blocks.Sources.RealExpression SupSetTemp(y=TSet)
    annotation (Placement(transformation(extent={{-8,76},{12,96}})));
  Modelica.Blocks.Sources.RealExpression souSetTemp(y=TSouSet)
    annotation (Placement(transformation(extent={{-60,-106},{-40,-86}})));
  Buildings.Fluid.Sensors.TemperatureTwoPort retTemp(tau=0, redeclare package Medium =
        MediumW, m_flow_nominal=0.3)
    annotation (Placement(transformation(extent={{-60,-10},{-40,10}})));
  Buildings.Fluid.Sensors.TemperatureTwoPort supTemp(tau=0, redeclare package Medium =
        MediumW, m_flow_nominal=0.3)
    annotation (Placement(transformation(extent={{52,-2},{72,18}})));
  Buildings.Fluid.Storage.StratifiedEnhanced storage(
    redeclare package Medium = MediumW,
    m_flow_nominal=nominal_mass_flow_radiator_loop,
    VTan=VTan,
    hTan=hTan,
    dIns=dIns,
    kIns=kIns,
    T_start=T_start,
    nSeg=nSeg) if useStorageTank
    annotation (Placement(transformation(extent={{-90,20},{-50,60}})));
          Modelica.Blocks.Routing.RealPassThrough pumpDemandSignal
    annotation (Placement(transformation(extent={{-86,-120},{-60,-94}})));
equation
  connect(souPum.ports[1],heaPum. port_a2)
    annotation (Line(points={{42,-62},{32,-62},{32,-4},{26,-4}},
                                             color={0,127,255}));
  connect(heaPum.port_b2,souVol. ports[1])
    annotation (Line(points={{6,-4},{-24,-4},{-24,-64},{-30,-64}},
                                                               color={0,127,255}));
  connect(modus.y, heaPum.uMod) annotation (Line(points={{13,68},{14,68},{14,46},
          {-2,46},{-2,2},{5,2}},
                     color={255,127,0}));
  connect(SupSetTemp.y, heaPum.TSet) annotation (Line(points={{13,86},{18,86},{18,
          16},{0,16},{0,11},{4.6,11}},
                         color={0,0,127}));
  connect(souSetTemp.y, souPum.T_in) annotation (Line(points={{-39,-96},{74,-96},
          {74,-66},{64,-66}}, color={0,0,127}));

  connect(retTemp.port_b, heaPum.port_a1)
    annotation (Line(points={{-40,0},{0,0},{0,8},{6,8}}, color={0,127,255}));
  connect(heaPum.port_b1,supTemp. port_a) annotation (Line(points={{26,8},{52,8}},
                            color={0,127,255}));
  connect(supTemp.port_b, port_b)
    annotation (Line(points={{72,8},{86,8},{86,0},{100,0}},
                                                        color={0,127,255}));
  connect(loaVol.ports[1], retTemp.port_b) annotation (Line(points={{-50,-36},{-54,
          -36},{-54,-18},{-36,-18},{-36,0},{-40,0}}, color={0,127,255}));


          if useStorageTank then
  connect(port_a, storage.port_a) annotation (Line(points={{-100,0},{-86,0},{-86,
          14},{-94,14},{-94,66},{-70,66},{-70,60}}, color={0,127,255}));
  connect(storage.port_b, retTemp.port_a)
    annotation (Line(points={{-70,20},{-70,0},{-60,0}}, color={0,127,255}));

          else
  connect(port_a, retTemp.port_a)
    annotation (Line(points={{-100,0},{-60,0}}, color={0,127,255}));
 end if;
  annotation (Icon(coordinateSystem(extent={{-100,-120},{100,100}}), graphics={
Rectangle(fillPattern=FillPattern.Solid, extent={{-80,80},{80,-80}}),
Rectangle(
  fillColor={255,255,255},
          fillPattern=FillPattern.Solid,
          extent={{-68,70},{70,-70}}),
        Polygon(
          lineColor={0,0,255},
          fillColor={0,0,255},
          fillPattern=FillPattern.Solid,
          points={{-68,18},{-68,18},{-54,32},{-28,16},{0,30},{26,16},{46,32},{70,
              18},{70,18},{70,-70},{70,-70},{-68,-70},{-68,-70},{-68,18}},
          smooth=Smooth.Bezier)}), Diagram(coordinateSystem(extent={{-100,-120},
            {100,100}}), graphics={
                              Line(points={{-18,-52}},color={28,108,200})}));
    end PartialWaterWaterHeatPump;
    partial model PartialAirWaterHeatPump
  "Air-to-water heat pump charging a buffer through its own condenser pump, with a weather-compensated supply temperature"
replaceable package MediumW = Modelica.Media.Interfaces.PartialMedium
"Medium model" annotation (choicesAllMatching=true);
  extends
      Buildings.Fluid.Interfaces.PartialTwoPort(
                                    redeclare package Medium = MediumW);

  parameter Boolean useStorageTank=false
    "Use a buffer tank of volume VTan, else a hydraulic separator of VSep"
annotation (Dialog(tab="Storage tank", group="Properties"));
  // Boiler parameters shared by every production variant, not used by the heat pump
  parameter Real a[:]={0.9} "Coefficients for efficiency curve (not used)";
  parameter Buildings.Fluid.Types.EfficiencyCurves effCur=Buildings.Fluid.Types.EfficiencyCurves.Constant
    "Curve used to compute the efficiency (not used)";
  parameter Modelica.Units.SI.Temperature T_nominal=353.15 "Not used";
  parameter Buildings.Fluid.Data.Fuels.Generic fue "Fuel type (not used)"
    annotation (choicesAllMatching=true);
  parameter Boolean linearizeFlowResistance=false "Not used";
  parameter Modelica.Units.SI.PressureDifference dp_nominal(min=0, displayUnit="Pa")=5000
    "Pressure drop of the hydraulic separator or of the buffer";
  parameter Modelica.Units.SI.Pressure dp[:]=(3000 + 2000)*{2,1} "Not used";
  parameter Real V_flow[:]=0.001/1000*{0.5,1} "Not used";
  parameter Real deltaM=0.1 "Not used";
  parameter Modelica.Units.SI.MassFlowRate nominal_mass_flow_rate_boiler "Not used";
  parameter Modelica.Units.SI.MassFlowRate nominal_mass_flow_radiator_loop
    "Nominal mass flow rate of the heating circuit";
  parameter Boolean show_T=false;
  parameter Modelica.Units.SI.ThermalConductance UA=0 "Not used";
  parameter Modelica.Units.SI.Volume VWat=0 "Not used";
  parameter Modelica.Units.SI.Mass mDry=0 "Not used";

  // Heat pump
  parameter Modelica.Units.SI.Power Q_flow_nominal
    "Heating capacity at the design point: design outdoor temperature TEvaHea_nominal and supply temperature TSet";
  parameter Modelica.Units.SI.Temperature TSet=323.15
    "Supply temperature at the design outdoor temperature (heating curve)";
  parameter Modelica.Units.SI.Temperature TSupMin=303.15
    "Supply temperature at the heating limit (heating curve)";
  parameter Modelica.Units.SI.Temperature TOutDes=265.15
    "Design outdoor temperature (heating curve), -8 degC for Uccle";
  parameter Modelica.Units.SI.Temperature TOutHeaLim=289.15
    "Outdoor temperature above which the heat pump does not heat";
  parameter Modelica.Units.SI.TemperatureDifference dTHys=5
    "Width of the buffer temperature band switching the heat pump on and off";
  parameter Boolean useOutdoorAirSource=true
    "= true, the evaporator takes the outdoor air; else the constant TSouSet";
  parameter Modelica.Units.SI.Temperature TSouSet=278.15
    "Source temperature when useOutdoorAirSource is false";
  parameter Modelica.Units.SI.Temperature TEvaHea_nominal=TOutDes
    "Source (outdoor air) temperature at the design point";
  parameter Modelica.Units.SI.MassFlowRate mSou_flow_nominal=airToWaterTableData2D.mEva_flow_nominal
    "Source side air mass flow rate";
  parameter Modelica.Units.SI.MassFlowRate mLoa_flow_nominal=airToWaterTableData2D.mCon_flow_nominal
    "Condenser water mass flow rate when the heat pump runs";
  parameter Modelica.Units.SI.Time minOnTime=300 "Minimum compressor on time";
  parameter Modelica.Units.SI.Time minOffTime=300 "Minimum compressor off time";
  parameter Real kCom(unit="1/K")=0.1 "Gain of the compressor speed controller";
  parameter Modelica.Units.SI.Time TiCom=300 "Integral time of the compressor speed controller";
  parameter Real yComMin=0.3 "Minimum compressor speed when running";
  parameter Integer modusValue=1 "Not used";

  // Buffer
  parameter Modelica.Units.SI.Volume VTan "Buffer tank volume";
  parameter Modelica.Units.SI.Volume VSep=1.5E-5*Q_flow_nominal
    "Water volume of the hydraulic separator and of the heat pump when there is no buffer tank, 15 l/kW";
  parameter Modelica.Units.SI.Length hTan "Height of tank (without insulation)";
  parameter Modelica.Units.SI.Length dIns "Thickness of insulation";
  parameter Modelica.Units.SI.ThermalConductivity kIns=0.04
    "Specific heat conductivity of insulation";
  parameter Integer nSeg(min=2) = 2 "Not used, the buffer is fully mixed";
  parameter Modelica.Units.SI.Temperature TAmbient=288.15
    "Temperature of the room around the buffer tank";
  parameter Modelica.Units.SI.Temperature T_start=TSet
    "Initial temperature of the buffer and of the heat pump water";
  final parameter Modelica.Units.SI.Length rTan=sqrt(VTan/(Modelica.Constants.pi*hTan))
    "Inner radius of the buffer tank";
  final parameter Modelica.Units.SI.ThermalConductance UATan=if useStorageTank then
    kIns/dIns*(2*Modelica.Constants.pi*rTan*hTan + 2*Modelica.Constants.pi*rTan^2) else 0
    "Heat loss conductance of the buffer tank";

  Buildings.Fluid.HeatPumps.ModularReversible.AirToWaterTableData2D
airToWaterTableData2D(
    redeclare package MediumCon = MediumW,
    use_intSafCtr=true,
    QHea_flow_nominal=Q_flow_nominal,
    TConHea_nominal=TSet,
    TEvaHea_nominal=TEvaHea_nominal,
    TConCoo_nominal=280.15,
    TEvaCoo_nominal=308.15,
    dpCon_nominal=2000,
    dpEva_nominal=200,
    TCon_start=T_start,
    energyDynamics=Modelica.Fluid.Types.Dynamics.FixedInitial,
redeclare
  Buildings.Fluid.HeatPumps.ModularReversible.Data.TableData2D.EN14511.Vitocal251A08
  datTabHea,
redeclare
  Buildings.Fluid.Chillers.ModularReversible.Data.TableData2D.EN14511.Vitocal251A08
  datTabCoo,
redeclare Buildings.Fluid.HeatPumps.ModularReversible.Controls.Safety.Data.Wuellhorst2021 safCtrPar(
    use_minOnTime=true,
    minOnTime=minOnTime,
    use_minOffTime=true,
    minOffTime=minOffTime,
    use_maxCycRat=false))
    "Heat pump (cooling data only to complete the reversible model; it never cools)"
annotation (Placement(transformation(extent={{-14,-12},{24,26}})));
  Buildings.Fluid.Sources.MassFlowSource_T souPum(
    redeclare package Medium = Buildings.Media.Air,
    m_flow=mSou_flow_nominal,
    use_T_in=true,
    nPorts=1) "Air blown through the evaporator"
    annotation (Placement(transformation(extent={{-10,-10},{10,10}}, rotation=180, origin={52,-62})));
  Buildings.Fluid.Sources.Boundary_pT souVol(redeclare package Medium =
    Buildings.Media.Air, nPorts=1) "Air leaving the evaporator"
    annotation (Placement(transformation(extent={{-50,-74},{-30,-54}})));
  Buildings.Fluid.MixingVolumes.MixingVolume buf(
    redeclare package Medium = MediumW,
    energyDynamics=Modelica.Fluid.Types.Dynamics.FixedInitial,
    T_start=T_start,
    m_flow_nominal=max(mLoa_flow_nominal, nominal_mass_flow_radiator_loop),
    V=if useStorageTank then VTan else VSep,
    nPorts=5) "Buffer tank or hydraulic separator decoupling the heat pump from the heating circuit"
    annotation (Placement(transformation(extent={{-80,20},{-60,40}})));
  Buildings.Fluid.Sources.Boundary_pT bou(redeclare package Medium = MediumW, nPorts=1)
    "Pressure of the water circuits" annotation (Placement(transformation(extent={{-110,40},{-90,60}})));
  Modelica.Thermal.HeatTransfer.Components.ThermalConductor tanLos(G=UATan)
    "Heat loss of the buffer tank" annotation (Placement(transformation(extent={{-60,60},{-40,80}})));
  Buildings.HeatTransfer.Sources.FixedTemperature TAmb(T=TAmbient)
    "Room around the buffer tank" annotation (Placement(transformation(extent={{-20,60},{-40,80}})));
  Modelica.Thermal.HeatTransfer.Sensors.TemperatureSensor TBuf "Buffer temperature"
    annotation (Placement(transformation(extent={{-60,80},{-40,100}})));
  Buildings.Fluid.Movers.Preconfigured.FlowControlled_m_flow pumCon(
    redeclare package Medium = MediumW,
    m_flow_nominal=mLoa_flow_nominal,
    dp_nominal=airToWaterTableData2D.dpCon_nominal + dp_nominal,
    use_riseTime=false,
    energyDynamics=Modelica.Fluid.Types.Dynamics.SteadyState)
    "Condenser pump, running with the compressor"
    annotation (Placement(transformation(extent={{-50,-10},{-30,10}})));
  Buildings.Fluid.FixedResistances.PressureDrop resBuf(
    redeclare package Medium = MediumW,
    m_flow_nominal=mLoa_flow_nominal,
    dp_nominal=dp_nominal) "Pressure drop of the heat pump piping"
    annotation (Placement(transformation(extent={{40,40},{60,60}})));
  Buildings.Fluid.Sensors.TemperatureTwoPort retTemp(tau=0, redeclare package Medium=MediumW,
    m_flow_nominal=nominal_mass_flow_radiator_loop, T_start=T_start)
    "Return temperature of the heating circuit" annotation (Placement(transformation(extent={{-100,-10},{-80,10}})));
  Buildings.Fluid.Sensors.TemperatureTwoPort supTemp(tau=0, redeclare package Medium=MediumW,
    m_flow_nominal=nominal_mass_flow_radiator_loop, T_start=T_start)
    "Supply temperature of the heating circuit" annotation (Placement(transformation(extent={{72,-10},{92,10}})));
  Buildings.Fluid.Sensors.TemperatureTwoPort conOutTem(tau=0, redeclare package Medium=MediumW,
    m_flow_nominal=mLoa_flow_nominal, T_start=T_start)
    "Water temperature leaving the condenser" annotation (Placement(transformation(extent={{30,10},{50,30}})));

  Modelica.Blocks.Routing.RealPassThrough pumpDemandSignal
    "Heat demand of the heating circuit, 1 when a room needs heat"
    annotation (Placement(transformation(extent={{-86,-120},{-60,-94}})));
  Modelica.Blocks.Routing.RealPassThrough TOut "Outdoor dry-bulb temperature"
    annotation (Placement(transformation(extent={{-120,-60},{-100,-40}})));
  Modelica.Blocks.Sources.RealExpression TSouExp(y=if useOutdoorAirSource then TOut.y else TSouSet)
    "Source air temperature" annotation (Placement(transformation(extent={{100,-80},{80,-60}})));
  Modelica.Blocks.Sources.RealExpression TSupSet(y=min(TSet, max(TSupMin,
    TSet + (TSupMin - TSet)*(TOut.y - TOutDes)/(TOutHeaLim - TOutDes))))
    "Supply temperature set point from the heating curve"
    annotation (Placement(transformation(extent={{-120,80},{-100,100}})));
  Modelica.Blocks.Logical.GreaterThreshold hasDem(threshold=0.5) "A room needs heat"
    annotation (Placement(transformation(extent={{-50,-110},{-30,-90}})));
  Modelica.Blocks.Logical.Hysteresis warOut(uLow=TOutHeaLim - 1, uHigh=TOutHeaLim + 1, pre_y_start=false)
    "Outdoor air above the heating limit" annotation (Placement(transformation(extent={{-90,-60},{-70,-40}})));
  Modelica.Blocks.Logical.Not heaSea "Heating season" annotation (Placement(transformation(extent={{-60,-60},{-40,-40}})));
  Modelica.Blocks.Logical.OnOffController bufCha(bandwidth=dTHys, pre_y_start=true)
    "Charges the buffer when it drops dTHys/2 below the set point, until it is dTHys/2 above"
    annotation (Placement(transformation(extent={{-20,80},{0,100}})));
  Modelica.Blocks.MathBoolean.And heaOn(nu=3) "The heat pump runs"
    annotation (Placement(transformation(extent={{20,-80},{40,-60}})));
  Modelica.Blocks.Sources.RealExpression TConSet(y=TSupSet.y + dTHys)
    "Condenser outlet set point, above the buffer band so that the buffer charges"
    annotation (Placement(transformation(extent={{20,80},{40,100}})));
  Buildings.Controls.OBC.CDL.Reals.PIDWithReset conPID(
    controllerType=Buildings.Controls.OBC.CDL.Types.SimpleController.PI,
    k=kCom,
    Ti=TiCom,
    yMax=1,
    yMin=yComMin,
    y_reset=yComMin) "Compressor speed controller"
    annotation (Placement(transformation(extent={{60,80},{80,100}})));
  Modelica.Blocks.Logical.Switch ySet "Compressor speed, zero when off"
    annotation (Placement(transformation(extent={{90,60},{110,80}})));
  Modelica.Blocks.Sources.Constant zer(k=0) annotation (Placement(transformation(extent={{60,40},{70,50}})));
  Buildings.Controls.OBC.CDL.Logical.TrueFalseHold pumOn(trueHoldDuration=minOnTime + 60, falseHoldDuration=0)
    "Condenser pump on while the compressor may run"
    annotation (Placement(transformation(extent={{50,-110},{70,-90}})));
  Modelica.Blocks.Math.BooleanToReal mPum(realTrue=mLoa_flow_nominal, realFalse=0)
    annotation (Placement(transformation(extent={{80,-110},{100,-90}})));
  Modelica.Blocks.Sources.BooleanConstant modus(k=true) "Heating mode"
    annotation (Placement(transformation(extent={{-8,58},{12,78}})));

  Modelica.Blocks.Sources.RealExpression PEle(y=airToWaterTableData2D.P + pumCon.P)
    "Electrical power of the compressor and of the condenser pump"
    annotation (Placement(transformation(extent={{120,-20},{140,0}})));
  Modelica.Blocks.Sources.RealExpression QHea(y=airToWaterTableData2D.QCon_flow)
    "Heat delivered by the heat pump" annotation (Placement(transformation(extent={{120,-40},{140,-20}})));
  Modelica.Blocks.Continuous.Integrator EEle(k=1/3.6E6) "Electrical energy [kWh]"
    annotation (Placement(transformation(extent={{150,-20},{170,0}})));
  Modelica.Blocks.Continuous.Integrator EHea(k=1/3.6E6) "Heat delivered [kWh]"
    annotation (Placement(transformation(extent={{150,-40},{170,-20}})));
equation
  connect(port_a, retTemp.port_a);
  connect(retTemp.port_b, buf.ports[1]);
  connect(buf.ports[2], supTemp.port_a);
  connect(supTemp.port_b, port_b);
  connect(buf.ports[3], pumCon.port_a);
  connect(pumCon.port_b, airToWaterTableData2D.port_a1);
  connect(airToWaterTableData2D.port_b1, conOutTem.port_a);
  connect(conOutTem.port_b, resBuf.port_a);
  connect(resBuf.port_b, buf.ports[4]);
  connect(bou.ports[1], buf.ports[5]);
  connect(buf.heatPort, tanLos.port_a);
  connect(tanLos.port_b, TAmb.port);
  connect(buf.heatPort, TBuf.port);
  connect(TSouExp.y, souPum.T_in);
  connect(souPum.ports[1], airToWaterTableData2D.port_a2);
  connect(airToWaterTableData2D.port_b2, souVol.ports[1]);
  connect(modus.y, airToWaterTableData2D.hea);
  connect(pumpDemandSignal.y, hasDem.u);
  connect(TOut.y, warOut.u);
  connect(warOut.y, heaSea.u);
  connect(TSupSet.y, bufCha.reference);
  connect(TBuf.T, bufCha.u);
  connect(hasDem.y, heaOn.u[1]);
  connect(heaSea.y, heaOn.u[2]);
  connect(bufCha.y, heaOn.u[3]);
  connect(TConSet.y, conPID.u_s);
  connect(conOutTem.T, conPID.u_m);
  connect(heaOn.y, conPID.trigger);
  connect(conPID.y, ySet.u1);
  connect(heaOn.y, ySet.u2);
  connect(zer.y, ySet.u3);
  connect(ySet.y, airToWaterTableData2D.ySet);
  connect(heaOn.y, pumOn.u);
  connect(pumOn.y, mPum.u);
  connect(mPum.y, pumCon.m_flow_in);
  connect(PEle.y, EEle.u);
  connect(QHea.y, EHea.u);
  annotation (Icon(coordinateSystem(extent={{-100,-120},{100,100}}), graphics={
    Rectangle(fillPattern=FillPattern.Solid, extent={{-80,80},{80,-80}}),
    Rectangle(
      fillColor={255,255,255},
  fillPattern=FillPattern.Solid,
  extent={{-68,70},{70,-70}}),
Polygon(
  lineColor={0,0,255},
  fillColor={0,0,255},
  fillPattern=FillPattern.Solid,
  points={{-68,18},{-68,18},{-54,32},{-28,16},{0,30},{26,16},{46,32},{70,
      18},{70,18},{70,-70},{70,-70},{-68,-70},{-68,-70},{-68,18}},
  smooth=Smooth.Bezier)}), Diagram(coordinateSystem(extent={{-100,-120},
    {100,100}})),
    Documentation(info="<html>
<p>Air-to-water heat pump (Buildings ModularReversible, Vitocal 251-A data scaled to
<code>Q_flow_nominal</code> at the design point) as in
Buildings.Fluid.HeatPumps.ModularReversible.Examples.AirToWater2D_OneRoomRadiator:</p>
<ul>
<li>A buffer tank (or a small hydraulic separator) decouples the heat pump from the heating circuit,
whose own pump and valves set the flow to the radiators.</li>
<li>The supply temperature set point follows a heating curve, from <code>TSet</code> at
<code>TOutDes</code> to <code>TSupMin</code> at <code>TOutHeaLim</code>.</li>
<li>The heat pump runs when a room needs heat, the outdoor air is below the heating limit and the
buffer is below the set point minus half the band <code>dTHys</code>; it then charges the buffer
until it is half the band above. A PI controller sets the compressor speed (at least
<code>yComMin</code>) on the condenser outlet temperature; its condenser pump runs with it.</li>
<li>The safety control of the library holds minimum on and off times, keeps the heat pump within
the operating envelope of the data and stops it without condenser flow.</li>
<li>The evaporator takes the outdoor air of the weather data (or <code>TSouSet</code>).</li>
</ul>
</html>"));
end PartialAirWaterHeatPump;

  end Boilers;

    package Ventilation
model PartialSystemD

  replaceable package Medium = Modelica.Media.Interfaces.PartialMedium
      "Medium model" annotation (choicesAllMatching=true);
    parameter Real m_flow_nominal=2*100*1.2/3600;
    parameter Real dp_nominal=200;
    parameter Real dpSup_nominal=dp_nominal "Pressure rise of the supply fan";
    parameter Real dpRet_nominal=dp_nominal "Pressure rise of the return fan";
    parameter Real eps=0.8;
  Buildings.Fluid.Movers.FlowControlled_dp
                           fanSup(use_riseTime=false, 
    energyDynamics=Modelica.Fluid.Types.Dynamics.FixedInitial,
    inputType=Buildings.Fluid.Types.InputType.Constant,
    nominalValuesDefineDefaultPressureCurve=true,
    redeclare package Medium = Medium,
    dp_nominal=dpSup_nominal,
    m_flow_nominal=m_flow_nominal) "Supply fan"
    annotation (Placement(transformation(extent={{4,6},{24,26}})));
  Buildings.Fluid.Movers.FlowControlled_dp
                           fanRet(use_riseTime=false, 
    energyDynamics=Modelica.Fluid.Types.Dynamics.FixedInitial,
    inputType=Buildings.Fluid.Types.InputType.Constant,
    nominalValuesDefineDefaultPressureCurve=true,
    redeclare package Medium = Medium,
    dp_nominal=dpRet_nominal,
    m_flow_nominal=m_flow_nominal) "Return fan"
    annotation (Placement(transformation(extent={{24,-34},{4,-14}})));
  Buildings.Fluid.HeatExchangers.ConstantEffectiveness
                                       hex(
    redeclare package Medium1 = Medium,
    redeclare package Medium2 = Medium,
    m1_flow_nominal=m_flow_nominal,
    m2_flow_nominal=m_flow_nominal,
    dp1_nominal=dp_nominal,
    dp2_nominal=dp_nominal, eps=eps)
    "Heat exchanger with constant heat recovery effectivity"
    annotation (Placement(transformation(extent={{-26,-14},{-6,6}})));
  Modelica.Fluid.Interfaces.FluidPort_b port_b(redeclare final package Medium =
               Medium)
    "Fluid connector b (positive design flow direction is from port_a to port_b)"
    annotation (Placement(transformation(extent={{118,1},{86,31}}),
  iconTransformation(extent={{110,31},{94,48}})));

  Modelica.Fluid.Interfaces.FluidPort_a port_a(redeclare final package Medium =
               Medium)
    "Fluid connector a (positive design flow direction is from port_a to port_b)"
    annotation (Placement(transformation(extent={{84,-40},{118,-8}}),
  iconTransformation(extent={{94,-48},{110,-31}})));
  Modelica.Blocks.Sources.RealExpression PFan(y=fanSup.P + fanRet.P)
    "Electrical power of the supply and return fans";
  Modelica.Blocks.Continuous.Integrator EFan(k=1/3.6E6) "Electrical energy of the fans [kWh]";
  Modelica.Blocks.Sources.RealExpression QRec(y=hex.Q1_flow)
    "Heat recovered from the extract air by the supply air";
  Buildings.Fluid.Sensors.TemperatureTwoPort TSup(tau=0, 
    redeclare package Medium = Medium,
    m_flow_nominal=m_flow_nominal,
    allowFlowReversal=false)
    annotation (Placement(transformation(extent={{48,6},{68,26}})));
Modelica.Fluid.Interfaces.FluidPorts_b ports[2](redeclare each package Medium =
        Medium, each m_flow(max=if flowDirection == Modelica.Fluid.Types.PortFlowDirection.Leaving
           then 0 else +Modelica.Constants.inf, min=if flowDirection ==
          Modelica.Fluid.Types.PortFlowDirection.Entering then 0 else -Modelica.Constants.inf))
                                               "Fluid ports"
  annotation (Placement(transformation(extent={{-110,38},{-90,-36}}),
      iconTransformation(extent={{-112,32},{-98,-28}})));
protected
parameter Modelica.Fluid.Types.PortFlowDirection flowDirection=Modelica.Fluid.Types.PortFlowDirection.Bidirectional
  "Allowed flow direction"
  annotation (Evaluate=true, Dialog(tab="Advanced"));
equation
  connect(PFan.y, EFan.u);
  connect(
    hex.port_b1, fanSup.port_a)
    annotation (Line(points={{-6,2},{-6,16},{4,16}}, color={0,127,255}));
  connect(
    hex.port_a2, fanRet.port_b) annotation (Line(points={{-6,-10},{-6,-24},
          {4,-24}}, color={0,127,255}));
  connect(
    fanRet.port_a, port_a)
    annotation (Line(points={{24,-24},{101,-24}}, color={0,127,255}));
  connect(
    fanSup.port_b, TSup.port_a)
    annotation (Line(points={{24,16},{48,16}}, color={0,127,255}));
  connect(
    TSup.port_b, port_b)
    annotation (Line(points={{68,16},{102,16}}, color={0,127,255}));
  connect(hex.port_a1, ports[1]) annotation (Line(points={{-26,2},{-84,2},{-84,-8.25},
          {-100,-8.25}}, color={0,127,255}));
  connect(hex.port_b2, ports[2]) annotation (Line(points={{-26,-10},{-84,-10},{-84,
          10.25},{-100,10.25}}, color={0,127,255}));
  annotation (Icon(coordinateSystem(preserveAspectRatio=false, extent={{-100,
            -60},
      {100,60}}), graphics={Rectangle(
    extent={{-102,80},{102,-82}},
    lineColor={215,215,215},
    fillColor={215,215,215},
    fillPattern=FillPattern.Forward),
        Ellipse(
          extent={{-58,66},{72,-66}},
          lineColor={28,108,200},
          fillColor={244,125,35},
          fillPattern=FillPattern.Solid),
        Ellipse(
          extent={{-46,54},{60,-54}},
          lineColor={28,108,200},
          fillColor={215,215,215},
          fillPattern=FillPattern.Solid),
        Polygon(
          points={{35,35},{-1,13},{1,-15},{-35,-35},{35,35}},
          lineColor={28,108,200},
          fillColor={0,0,0},
          fillPattern=FillPattern.Forward,
          origin={7,-1},
          rotation=-90),
        Polygon(
          points={{42,34},{6,12},{8,-16},{-28,-36},{42,34}},
          lineColor={28,108,200},
          fillColor={0,0,0},
          fillPattern=FillPattern.Forward)}),
                                        Diagram(coordinateSystem(
    preserveAspectRatio=false, extent={{-100,-60},{100,60}})));
end PartialSystemD;

      model SimpleHVACBuildings

        replaceable package Medium = Modelica.Media.Interfaces.PartialMedium
            "Medium model" annotation (choicesAllMatching=true);
        parameter Real m_flow_nominal=2*100*1.2/3600;
    parameter Real dp_nominal=200;
    parameter Real dpSup_nominal=dp_nominal "Pressure rise of the supply fan";
    parameter Real dpRet_nominal=dp_nominal "Pressure rise of the return fan";
    parameter Real eps=0.8;
        Buildings.Fluid.Movers.FlowControlled_dp
                                 fanSup(use_riseTime=false, 
          energyDynamics=Modelica.Fluid.Types.Dynamics.FixedInitial,
          inputType=Buildings.Fluid.Types.InputType.Constant,
          nominalValuesDefineDefaultPressureCurve=true,
          redeclare package Medium = Medium,
          dp_nominal=dpSup_nominal,
          m_flow_nominal=m_flow_nominal) "Supply fan"
          annotation (Placement(transformation(extent={{4,6},{24,26}})));
        Buildings.Fluid.Movers.FlowControlled_dp
                                 fanRet(use_riseTime=false, 
          energyDynamics=Modelica.Fluid.Types.Dynamics.FixedInitial,
          inputType=Buildings.Fluid.Types.InputType.Constant,
          nominalValuesDefineDefaultPressureCurve=true,
          redeclare package Medium = Medium,
          dp_nominal=dpRet_nominal,
          m_flow_nominal=m_flow_nominal) "Return fan"
          annotation (Placement(transformation(extent={{24,-34},{4,-14}})));
        Buildings.Fluid.HeatExchangers.ConstantEffectiveness
                                             hex(
          redeclare package Medium1 = Medium,
          redeclare package Medium2 = Medium,
          m1_flow_nominal=m_flow_nominal,
          m2_flow_nominal=m_flow_nominal,
          dp1_nominal=dp_nominal,
          dp2_nominal=dp_nominal,eps=eps)
          "Heat exchanger with constant heat recovery effectivity"
          annotation (Placement(transformation(extent={{-26,-14},{-6,6}})));
        Modelica.Fluid.Interfaces.FluidPort_b port_b(redeclare final package
            Medium = Medium)
          "Fluid connector b (positive design flow direction is from port_a to port_b)"
          annotation (Placement(transformation(extent={{118,1},{86,31}}),
        iconTransformation(extent={{110,31},{90,49}})));

        Modelica.Fluid.Interfaces.FluidPort_a port_a(redeclare final package
            Medium = Medium)
          "Fluid connector a (positive design flow direction is from port_a to port_b)"
          annotation (Placement(transformation(extent={{84,-40},{118,-8}}),
        iconTransformation(extent={{90,-49},{110,-31}})));
        Buildings.Fluid.Sources.Boundary_pT bou(
          T=295.15,
          nPorts=2,
          redeclare package Medium =                                                        Medium)
          annotation (Placement(transformation(extent={{-78,-14},{-58,6}})));
        Buildings.Fluid.Sensors.TemperatureTwoPort TSup(tau=0, 
          redeclare package Medium = Medium,
          m_flow_nominal=m_flow_nominal,
          allowFlowReversal=false)
          annotation (Placement(transformation(extent={{48,6},{68,26}})));
        Controls.BaseClasses.DataBus dataBus annotation (Placement(
              transformation(
          extent={{-120,22},{-80,62}}), iconTransformation(extent={{-102,36},{-82,
                  56}})));
      equation
        connect(
          hex.port_b1, fanSup.port_a)
          annotation (Line(points={{-6,2},{-6,16},{4,16}}, color={0,127,255}));
        connect(
          hex.port_a2, fanRet.port_b) annotation (Line(points={{-6,-10},{-6,-24},
                {4,-24}}, color={0,127,255}));
        connect(
          fanRet.port_a, port_a)
          annotation (Line(points={{24,-24},{101,-24}}, color={0,127,255}));
        connect(
          bou.ports[1], hex.port_b2) annotation (Line(points={{-58,-2},{-32,-2},
          {-32,-10},{-26,-10}}, color={0,127,255}));
        connect(
          bou.ports[2], hex.port_a1) annotation (Line(points={{-58,-6},{-32,-6},
          {-32,2},{-26,2}}, color={0,127,255}));
        connect(
          fanSup.port_b, TSup.port_a)
          annotation (Line(points={{24,16},{48,16}}, color={0,127,255}));
        connect(
          TSup.port_b, port_b)
          annotation (Line(points={{68,16},{102,16}}, color={0,127,255}));
        connect(
          TSup.T, dataBus.TSupAhu) annotation (Line(points={{58,27},{58,42},{
          -100,42}}, color={0,0,127}), Text(
      string="%second",
      index=1,
      extent={{-6,3},{-6,3}},
      horizontalAlignment=TextAlignment.Right));
        annotation (Icon(coordinateSystem(preserveAspectRatio=false, extent={{-100,
                  -60},
            {100,60}}), graphics={Rectangle(
          extent={{-102,80},{102,-82}},
          lineColor={215,215,215},
          fillColor={215,215,215},
          fillPattern=FillPattern.Forward),
              Ellipse(
                extent={{-58,66},{72,-66}},
                lineColor={28,108,200},
                fillColor={244,125,35},
                fillPattern=FillPattern.Solid),
              Ellipse(
                extent={{-46,54},{60,-54}},
                lineColor={28,108,200},
                fillColor={215,215,215},
                fillPattern=FillPattern.Solid),
              Polygon(
                points={{35,35},{-1,13},{1,-15},{-35,-35},{35,35}},
                lineColor={28,108,200},
                fillColor={0,0,0},
                fillPattern=FillPattern.Forward,
                origin={7,-1},
                rotation=-90),
              Polygon(
                points={{42,34},{6,12},{8,-16},{-28,-36},{42,34}},
                lineColor={28,108,200},
                fillColor={0,0,0},
                fillPattern=FillPattern.Forward)}),
                                              Diagram(coordinateSystem(
          preserveAspectRatio=false, extent={{-100,-60},{100,60}})));
      end SimpleHVACBuildings;

        partial model PartialAhu
          replaceable package MediumA = Modelica.Media.Interfaces.PartialMedium
          "Medium model" annotation (choicesAllMatching=true);

        constant Integer numZon(min=2) = 2 "Total number of served VAV boxes";

        parameter Modelica.Units.SI.Volume VRoo[numZon] "Room volume per zone";
        parameter Modelica.Units.SI.Area AFlo[numZon] "Floor area per zone";

        final parameter Modelica.Units.SI.Area ATot=sum(AFlo)
          "Total floor area for all zone";

        constant Real conv=1.2/3600
          "Conversion factor for nominal mass flow rate";

        parameter Modelica.Units.SI.HeatFlowRate QHeaAHU_flow_nominal(min=0)=
          mHeaAir_flow_nominal*Buildings.Utilities.Psychrometrics.Constants.cpAir
          *                                                                 (
          THeaAirSup_nominal - THeaAirMix_nominal)
          "Nominal heating heat flow rate of air handler unit coil";

        parameter Modelica.Units.SI.HeatFlowRate QCooAHU_flow_nominal(max=0) = 1.3
          *mCooAir_flow_nominal*Buildings.Utilities.Psychrometrics.Constants.cpAir
          *                                                                 (
          TCooAirSup_nominal - TCooAirMix_nominal)
          "Nominal total cooling heat flow rate of air handler unit coil (negative number)";

        parameter Modelica.Units.SI.MassFlowRate mCooVAV_flow_nominal[numZon]
          "Design mass flow rate per zone for cooling"
          annotation (Dialog(group="Nominal mass flow rate"));

        parameter Modelica.Units.SI.MassFlowRate mHeaVAV_flow_nominal[numZon]=0.3
            *mCooVAV_flow_nominal "Design mass flow rate per zone for heating"
          annotation (Dialog(group="Nominal mass flow rate"));

        parameter Modelica.Units.SI.MassFlowRate mAir_flow_nominal=0.01
          "Nominal mass flow rate for fan"
          annotation (Dialog(group="Nominal mass flow rate"));
        parameter Modelica.Units.SI.MassFlowRate mCooAir_flow_nominal=0.7*sum(
            mCooVAV_flow_nominal) "Nominal mass flow rate for fan"
          annotation (Dialog(group="Nominal mass flow rate"));
        parameter Modelica.Units.SI.MassFlowRate mHeaAir_flow_nominal=0.7*sum(
            mHeaVAV_flow_nominal) "Nominal mass flow rate for fan"
          annotation (Dialog(group="Nominal mass flow rate"));

        parameter Modelica.Units.SI.MassFlowRate mHeaWat_flow_nominal=
            QHeaAHU_flow_nominal/Buildings.Utilities.Psychrometrics.Constants.cpWatLiq
            /10 "Nominal water mass flow rate for heating coil in AHU"
          annotation (Dialog(group="Nominal mass flow rate"));
        parameter Modelica.Units.SI.MassFlowRate mCooWat_flow_nominal=
            QCooAHU_flow_nominal/Buildings.Utilities.Psychrometrics.Constants.cpWatLiq
            /(-6) "Nominal water mass flow rate for cooling coil"
          annotation (Dialog(group="Nominal mass flow rate"));

        parameter Real ratOAFlo_A(final unit="m3/(s.m2)") = 0.3e-3
          "Outdoor airflow rate required per unit area";
        parameter Real ratOAFlo_P=2.5e-3
          "Outdoor airflow rate required per person";
        parameter Real ratP_A=5e-2 "Occupant density";
        parameter Real effZ(final unit="1") = 0.8
          "Zone air distribution effectiveness (limiting value)";
        parameter Real divP(final unit="1") = 0.7 "Occupant diversity ratio";

        parameter Modelica.Units.SI.VolumeFlowRate VZonOA_flow_nominal[numZon]=
                                                                     (ratOAFlo_P
            *ratP_A + ratOAFlo_A)*AFlo/effZ
          "Zone outdoor air flow rate of each VAV box";

        parameter Modelica.Units.SI.VolumeFlowRate Vou_flow_nominal=
                                                          (divP*ratOAFlo_P*ratP_A +
            ratOAFlo_A)
                      *sum(AFlo) "System uncorrected outdoor air flow rate";
        parameter Real effVen(final unit="1") = if divP < 0.6 then 0.88*divP + 0.22
           else 0.75 "System ventilation efficiency";
        parameter Modelica.Units.SI.VolumeFlowRate Vot_flow_nominal=
            Vou_flow_nominal/effVen "System design outdoor air flow rate";

        parameter Modelica.Units.SI.Temperature THeaOn=293.15
          "Heating setpoint during on"
          annotation (Dialog(group="Room temperature setpoints"));
        parameter Modelica.Units.SI.Temperature THeaOff=285.15
          "Heating setpoint during off"
          annotation (Dialog(group="Room temperature setpoints"));
        parameter Modelica.Units.SI.Temperature TCooOn=297.15
          "Cooling setpoint during on"
          annotation (Dialog(group="Room temperature setpoints"));
        parameter Modelica.Units.SI.Temperature TCooOff=303.15
          "Cooling setpoint during off"
          annotation (Dialog(group="Room temperature setpoints"));
        parameter Modelica.Units.SI.PressureDifference dpBuiStaSet(min=0) = 12
          "Building static pressure";
        parameter Real yFanMin=0.1 "Minimum fan speed";

        parameter Modelica.Units.SI.Temperature TCooAirMix_nominal(displayUnit="degC")=
             303.15
          "Mixed air temperature during cooling nominal conditions (used to size cooling coil)"
          annotation (Dialog(group="Air handler unit nominal temperatures and humidity"));
        parameter Modelica.Units.SI.Temperature TCooAirSup_nominal(displayUnit="degC")=
             285.15
          "Supply air temperature during cooling nominal conditions (used to size cooling coil)"
          annotation (Dialog(group="Air handler unit nominal temperatures and humidity"));
        parameter Modelica.Units.SI.MassFraction wCooAirMix_nominal=0.017
          "Humidity ratio of mixed air at a nominal conditions used to size cooling coil (in kg/kg dry total)"
          annotation (Dialog(group="Air handler unit nominal temperatures and humidity"));
        parameter Modelica.Units.SI.Temperature TCooWatInl_nominal(displayUnit="degC")=
             279.15 "Cooling coil nominal inlet water temperature" annotation (
            Dialog(group="Air handler unit nominal temperatures and humidity"));

        parameter Modelica.Units.SI.Temperature THeaAirMix_nominal(displayUnit="degC")=
             277.15
          "Mixed air temperature during heating nominal conditions (used to size heating coil)"
          annotation (Dialog(group="Air handler unit nominal temperatures and humidity"));
        parameter Modelica.Units.SI.Temperature THeaAirSup_nominal(displayUnit="degC")=
             285.15
          "Supply air temperature during heating nominal conditions (used to size heating coil)"
          annotation (Dialog(group="Air handler unit nominal temperatures and humidity"));
        parameter Modelica.Units.SI.Temperature THeaWatInl_nominal(displayUnit="degC")
          "Reheat coil nominal inlet water temperature" annotation (Dialog(
              group="Air handler unit nominal temperatures and humidity"));

        parameter Boolean allowFlowReversal=false
          "= false to simplify equations, assuming, but not enforcing, no flow reversal"
          annotation (Evaluate=true);

        Buildings.Fluid.Movers.Preconfigured.SpeedControlled_y fanSup(use_riseTime=false, 
          redeclare package Medium = MediumA,
          m_flow_nominal=mAir_flow_nominal,
          dp_nominal=780 + 10 + dpBuiStaSet,
          energyDynamics=Modelica.Fluid.Types.Dynamics.FixedInitial)
                                                           "Supply air fan"
          annotation (Placement(transformation(extent={{246,-82},{266,-62}})));
        Buildings.Fluid.Sensors.VolumeFlowRate senSupFlo(redeclare package
            Medium =
             MediumA, m_flow_nominal=mAir_flow_nominal)
          "Sensor for supply fan flow rate"
          annotation (Placement(transformation(extent={{346,-82},{366,-62}})));
        Buildings.Fluid.Sensors.TemperatureTwoPort TSup(tau=0, 
          redeclare package Medium = MediumA,
          m_flow_nominal=mAir_flow_nominal,
          allowFlowReversal=allowFlowReversal)
          annotation (Placement(transformation(extent={{276,-82},{296,-62}})));
        Buildings.Fluid.Sensors.TemperatureTwoPort TMix(tau=0, 
          redeclare package Medium = MediumA,
          m_flow_nominal=mAir_flow_nominal,
          allowFlowReversal=allowFlowReversal,
          transferHeat=true) "Mixed air temperature sensor"
          annotation (Placement(transformation(extent={{82,-82},{102,-62}})));
        Buildings.Fluid.Sensors.VolumeFlowRate VOut1(redeclare package Medium
            = MediumA, m_flow_nominal=mAir_flow_nominal)
          "Outside air volume flow rate"
          annotation (Placement(transformation(extent={{-68,-80},{-48,-60}})));
        Buildings.Fluid.Actuators.Dampers.Exponential
                                  damRet(use_strokeTime=false, 
          redeclare package Medium = MediumA,
          m_flow_nominal=mAir_flow_nominal,
          from_dp=false,
          dpDamper_nominal=5,
          dpFixed_nominal=5)
                   "Return air damper" annotation (Placement(transformation(
              origin={52,-6},
              extent={{10,-10},{-10,10}},
              rotation=90)));
        Buildings.Fluid.Actuators.Dampers.Exponential
                                  damOut(use_strokeTime=false, 
          redeclare package Medium = MediumA,
          m_flow_nominal=mAir_flow_nominal,
          from_dp=false,
          dpDamper_nominal=5,
          dpFixed_nominal=5)
                   "Outdoor air damper"
          annotation (Placement(transformation(extent={{2,-80},{22,-60}})));
        Buildings.Fluid.FixedResistances.PressureDrop
                                  dpSupDuc(
          m_flow_nominal=mAir_flow_nominal,
          redeclare package Medium = MediumA,
          allowFlowReversal=allowFlowReversal,
          dp_nominal=200 + 200 + 100 + 40)
                                 "Pressure drop for supply duct"
          annotation (Placement(transformation(extent={{196,-82},{216,-62}})));
        Buildings.Fluid.FixedResistances.Junction
                              splRetOut(
          redeclare package Medium = MediumA,
          tau=15,
          m_flow_nominal=mAir_flow_nominal*{1,1,1},
          energyDynamics=Modelica.Fluid.Types.Dynamics.FixedInitial,
          dp_nominal(each displayUnit="Pa") = {0,0,0},
          portFlowDirection_1=if allowFlowReversal then Modelica.Fluid.Types.PortFlowDirection.Bidirectional
               else Modelica.Fluid.Types.PortFlowDirection.Entering,
          portFlowDirection_2=if allowFlowReversal then Modelica.Fluid.Types.PortFlowDirection.Bidirectional
               else Modelica.Fluid.Types.PortFlowDirection.Leaving,
          portFlowDirection_3=if allowFlowReversal then Modelica.Fluid.Types.PortFlowDirection.Bidirectional
               else Modelica.Fluid.Types.PortFlowDirection.Entering,
          linearized=true) "Flow splitter" annotation (Placement(transformation(
              extent={{-10,10},{10,-10}},
              rotation=0,
              origin={52,-70})));
        Buildings.Fluid.Actuators.Dampers.Exponential damExh(use_strokeTime=false, 
          from_dp=false,
          dpFixed_nominal=5,
          redeclare package Medium = MediumA,
          m_flow_nominal=mAir_flow_nominal,
          dpDamper_nominal=5)
                    "Exhaust air damper"
          annotation (Placement(transformation(extent={{-16,-14},{-36,6}})));
        Buildings.Fluid.FixedResistances.PressureDrop dpRetDuc(
          m_flow_nominal=mAir_flow_nominal,
          redeclare package Medium = MediumA,
          allowFlowReversal=allowFlowReversal,
          dp_nominal=40)
               "Pressure drop for return duct"
          annotation (Placement(transformation(extent={{368,0},{348,20}})));
        Buildings.Fluid.Sensors.VolumeFlowRate senRetFlo(redeclare package
            Medium =
             MediumA, m_flow_nominal=mAir_flow_nominal)
          "Sensor for return fan flow rate"
          annotation (Placement(transformation(extent={{234,0},{214,20}})));
        Buildings.Fluid.Sensors.TemperatureTwoPort TRet(tau=0, 
          redeclare package Medium = MediumA,
          m_flow_nominal=mAir_flow_nominal,
          allowFlowReversal=allowFlowReversal)
                                     "Return air temperature sensor"
          annotation (Placement(transformation(extent={{138,0},{118,20}})));
        Buildings.Fluid.Movers.Preconfigured.SpeedControlled_y fanSup1(use_riseTime=false, 
          redeclare package Medium = MediumA,
          m_flow_nominal=mAir_flow_nominal,
          dp_nominal=780 + 10 + dpBuiStaSet,
          energyDynamics=Modelica.Fluid.Types.Dynamics.FixedInitial)
                                                           "Supply air fan"
          annotation (Placement(transformation(extent={{278,0},{258,20}})));
        Modelica.Fluid.Interfaces.FluidPort_b port_b(redeclare final package
            Medium = MediumA)
          "Fluid connector b (positive design flow direction is from port_a to port_b)"
          annotation (Placement(transformation(extent={{556,-5},{524,25}}),
              iconTransformation(extent={{562,16},{520,61}})));
        Modelica.Fluid.Interfaces.FluidPort_a port_a(redeclare final package
            Medium = MediumA)
          "Fluid connector a (positive design flow direction is from port_a to port_b)"
          annotation (Placement(transformation(extent={{522,-90},{556,-58}}),
              iconTransformation(extent={{522,-96},{564,-53}})));
        Modelica.Fluid.Interfaces.FluidPorts_b ports[2](redeclare each package
            Medium =
           MediumA, each m_flow(max=if flowDirection == Modelica.Fluid.Types.PortFlowDirection.Leaving then 0
                 else +Modelica.Constants.inf, min=if flowDirection == Modelica.Fluid.Types.PortFlowDirection.Entering
                 then 0 else -Modelica.Constants.inf)) "Fluid ports"
          annotation (Placement(transformation(extent={{-110,54},{-76,-100}}),
              iconTransformation(extent={{-110,54},{-76,-100}})));
        Buildings.Fluid.Sensors.RelativePressure dpDisSupFan(redeclare package
            Medium = MediumA) "Supply fan static discharge pressure"
          annotation (Placement(transformation(
              extent={{-18,22},{18,-22}},
              rotation=90,
              origin={404,-28})));
        Buildings.Fluid.Sensors.TemperatureTwoPort TOut(tau=0, 
          redeclare package Medium = MediumA,
          m_flow_nominal=mAir_flow_nominal,
          allowFlowReversal=allowFlowReversal,
          transferHeat=true) "Mixed air temperature sensor"
          annotation (Placement(transformation(extent={{-32,-80},{-12,-60}})));

      protected
        parameter Modelica.Fluid.Types.PortFlowDirection flowDirection=Modelica.Fluid.Types.PortFlowDirection.Bidirectional
          "Allowed flow direction"
          annotation (Evaluate=true, Dialog(tab="Advanced"));
        equation
        connect(TSup.port_a, fanSup.port_b)
                                  annotation (Line(
            points={{276,-72},{266,-72}},
            color={0,127,255},
            smooth=Smooth.None,
            thickness=0.5));
        connect(TSup.port_b, senSupFlo.port_a)
          annotation (Line(points={{296,-72},{346,-72}}, color={0,127,255}));
        connect(dpSupDuc.port_b, fanSup.port_a)
          annotation (Line(points={{216,-72},{246,-72}}, color={0,127,255}));
        connect(damOut.port_b, splRetOut.port_1)
          annotation (Line(points={{22,-70},{42,-70}}, color={0,127,255}));
        connect(splRetOut.port_2, TMix.port_a) annotation (Line(points={{62,-70},
                {72,-70},{72,-72},{82,-72}}, color={0,127,255}));
        connect(damRet.port_b, splRetOut.port_3)
                                       annotation (Line(points={{52,-16},{52,-60}},
              color={0,127,255}));
        connect(
        dpSupDuc.port_a, TMix.port_b)
          annotation (Line(points={{196,-72},{102,-72}}, color={0,127,255}));
        connect(senRetFlo.port_b, TRet.port_a)
                                     annotation (Line(points={{214,10},{138,10}},
              color={0,127,255}));
        connect(
        TRet.port_b, damRet.port_a) annotation (Line(points={{118,10},{52,10},{52,
                4}}, color={0,127,255}));
        connect(
        TRet.port_b, damExh.port_a) annotation (Line(points={{118,10},{-6,10},{-6,
                -4},{-16,-4}}, color={0,127,255}));
        connect(
        senRetFlo.port_a, fanSup1.port_b)
          annotation (Line(points={{234,10},{258,10}}, color={0,127,255}));
        connect(
        fanSup1.port_a, dpRetDuc.port_b)
          annotation (Line(points={{278,10},{348,10}}, color={0,127,255}));
        connect(senSupFlo.port_b, port_a)
                                annotation (Line(points={{366,-72},{516,-72},{516,-74},
                {539,-74}}, color={0,127,255}));
        connect(dpRetDuc.port_a, port_b)
          annotation (Line(points={{368,10},{540,10}}, color={0,127,255}));
        connect(damExh.port_b, ports[1])
                               annotation (Line(points={{-36,-4},{-84,-4},{-84,15.5},
                {-93,15.5}},
                     color={0,127,255}));
        connect(VOut1.port_a, ports[2])
                              annotation (Line(points={{-68,-70},{-84,-70},{-84,
                -61.5},{-93,-61.5}},
                            color={0,127,255}));
        connect(dpDisSupFan.port_a, port_a)
                                  annotation (Line(points={{404,-46},{404,-72},{516,-72},
                {516,-74},{539,-74}}, color={0,127,255}));
        connect(VOut1.port_a, dpDisSupFan.port_b)
                                        annotation (Line(points={{-68,-70},{-84,-70},{
                -84,-26},{376,-26},{376,0},{404,0},{404,-10}}, color={0,127,255}));
        connect(VOut1.port_b, TOut.port_a)
          annotation (Line(points={{-48,-70},{-32,-70}}, color={0,127,255}));
        connect(TOut.port_b, damOut.port_a)
          annotation (Line(points={{-12,-70},{2,-70}}, color={0,127,255}));
        annotation (Icon(coordinateSystem(preserveAspectRatio=false, extent={{-100,
                  -180},
        {540,100}}), graphics={Rectangle(
                extent={{-100,128},{540,-194}},
                lineColor={215,215,215},
                fillColor={215,215,215},
                fillPattern=FillPattern.Solid),
                Ellipse(
                  extent={{180,42},{310,-90}},
                  lineColor={28,108,200},
                  fillColor={244,125,35},
                  fillPattern=FillPattern.Solid),
                Ellipse(
                  extent={{192,32},{298,-76}},
                  lineColor={28,108,200},
                  fillColor={215,215,215},
                  fillPattern=FillPattern.Solid),
                Polygon(
                  points={{280,10},{244,-12},{246,-40},{210,-60},{280,10}},
                  lineColor={28,108,200},
                  fillColor={0,0,0},
                  fillPattern=FillPattern.Forward),
                Polygon(
                  points={{35,35},{-1,13},{1,-15},{-35,-35},{35,35}},
                  lineColor={28,108,200},
                  fillColor={0,0,0},
                  fillPattern=FillPattern.Forward,
                  origin={245,-25},
                  rotation=-90)}),   Diagram(coordinateSystem(
        preserveAspectRatio=false, extent={{-100,-180},{540,100}})));
        end PartialAhu;

      partial model PartialPump
         replaceable package Medium = Modelica.Media.Interfaces.PartialMedium
             "Medium model for air" annotation (choicesAllMatching=true);

       parameter Modelica.Units.SI.MassFlowRate m_flow_nominal
         "Nominal mass flow rate of radiator loop";
       parameter Modelica.Units.SI.PressureDifference dp_nominal(displayUnit="Pa")
         "Pressure difference of loop";

       Buildings.Fluid.Movers.Preconfigured.SpeedControlled_y pumRad(use_riseTime=false, 
         redeclare package Medium = Medium,
         m_flow_nominal=m_flow_nominal,
         dp_nominal=dp_nominal,
         energyDynamics=Modelica.Fluid.Types.Dynamics.SteadyState)
         "Pump that serves the radiators" annotation (Placement(transformation(
             extent={{-10,-10},{10,10}},
             rotation=0,
             origin={-4,0})));
       Buildings.Fluid.Sensors.RelativePressure dpSen(redeclare package Medium =
             Medium)
         annotation (Placement(transformation(extent={{-10,-10},{10,10}},
             rotation=180,
             origin={-6,32})));
       Buildings.Fluid.Sensors.TemperatureTwoPort temSup(tau=0, redeclare package
            Medium =
             Medium, m_flow_nominal=m_flow_nominal)
         annotation (Placement(transformation(extent={{-10,-10},{10,10}},
             rotation=0,
             origin={42,0})));
       Buildings.Controls.OBC.CDL.Reals.MultiplyByParameter
                                                  gain(k=1/dp_nominal)
         "Gain used to normalize pressure measurement signal"
         annotation (Placement(transformation(extent={{10,-10},{-10,10}},
             rotation=-90,
             origin={-6,76})));
             extends Buildings.Fluid.Interfaces.PartialTwoPort;
      equation
       connect(pumRad.port_b,dpSen. port_a)
                                          annotation (Line(
           points={{6,0},{14,0},{14,32},{4,32}},
           color={0,127,255},
           smooth=Smooth.None));
       connect(dpSen.port_b,pumRad. port_a)
                                          annotation (Line(
           points={{-16,32},{-22,32},{-22,0},{-14,0}},
           color={0,127,255},
           smooth=Smooth.None));
       connect(pumRad.port_b,temSup. port_a) annotation (Line(
           points={{6,0},{32,0}},
           color={0,127,255},
           smooth=Smooth.None));
       connect(gain.u,dpSen. p_rel) annotation (Line(
           points={{-6,64},{-6,41}},
           color={0,0,127},
           smooth=Smooth.None));
       connect(port_a, pumRad.port_a)
         annotation (Line(points={{-100,0},{-14,0}}, color={0,127,255}));
       connect(temSup.port_b, port_b)
         annotation (Line(points={{52,0},{100,0}}, color={0,127,255}));
       annotation (Icon(coordinateSystem(preserveAspectRatio=false), graphics={
             Rectangle(
               extent={{-100,16},{100,-16}},
               lineColor={0,0,0},
               fillColor={0,127,255},
               fillPattern=FillPattern.HorizontalCylinder),
             Ellipse(
               extent={{-58,58},{58,-58}},
               lineColor={0,0,0},
               fillPattern=FillPattern.Sphere,
               fillColor={0,100,199}),
             Polygon(
               points={{0,50},{0,-50},{54,0},{0,50}},
               lineColor={0,0,0},
               pattern=LinePattern.None,
               fillPattern=FillPattern.HorizontalCylinder,
               fillColor={255,255,255}),
             Ellipse(
               extent={{4,16},{36,-16}},
               lineColor={0,0,0},
               fillPattern=FillPattern.Sphere,
               visible=energyDynamics <> Modelica.Fluid.Types.Dynamics.SteadyState,
               fillColor={0,100,199})}), Diagram(coordinateSystem(
               preserveAspectRatio=false)));
      end PartialPump;

    partial model PartialVAVBox
        "Supply box of a VAV system with a hot water reheat coil"
        extends Modelica.Blocks.Icons.Block;
      replaceable package MediumA = Modelica.Media.Interfaces.PartialMedium
            "Medium model for air" annotation (choicesAllMatching=true);

        parameter Boolean allowFlowReversal=true
          "= false to simplify equations, assuming, but not enforcing, no flow reversal";
        parameter Modelica.Units.SI.MassFlowRate mCooAir_flow_nominal
          "Nominal air mass flow rate from cooling sizing calculations";
        parameter Modelica.Units.SI.MassFlowRate mHeaAir_flow_nominal
          "Nominal air mass flow rate from heating sizing calculations";
        final parameter Modelica.Units.SI.MassFlowRate mHeaWat_flow_nominal=
            QHea_flow_nominal/(cpWatLiq*(THeaWatInl_nominal -
            THeaWatOut_nominal))
          "Nominal mass flow rate of hot water to reheat coil";
        parameter Modelica.Units.SI.Volume VRoo "Room volume";
        parameter Modelica.Units.SI.Temperature THeaWatInl_nominal(start=55 + 273.15,
            displayUnit="degC") "Reheat coil nominal inlet water temperature";
        parameter Modelica.Units.SI.Temperature THeaWatOut_nominal(start=
    THeaWatInl_nominal - 10, displayUnit="degC")
          "Reheat coil nominal outlet water temperature";
        parameter Modelica.Units.SI.Temperature THeaAirInl_nominal(start=12 + 273.15,
            displayUnit="degC")
          "Inlet air nominal temperature into VAV box during heating";
        parameter Modelica.Units.SI.Temperature THeaAirDis_nominal(start=28 + 273.15,
            displayUnit="degC")
          "Discharge air temperature from VAV box during heating";
        parameter Modelica.Units.SI.HeatFlowRate QHea_flow_nominal=
            mHeaAir_flow_nominal*cpAir*(THeaAirDis_nominal - THeaAirInl_nominal)
          "Nominal heating heat flow rate";
        Modelica.Fluid.Interfaces.FluidPort_a port_aAir(redeclare package
            Medium = MediumA)
          "Fluid connector a1 (positive design flow direction is from port_a1 to port_b1)"
          annotation (Placement(transformation(extent={{-10,-110},{10,-90}}),
    iconTransformation(extent={{-10,-110},{10,-90}})));
        Modelica.Fluid.Interfaces.FluidPort_a port_bAir(redeclare package
            Medium = MediumA)
          "Fluid connector b (positive design flow direction is from port_a1 to port_b1)"
          annotation (Placement(transformation(extent={{-10,90},{10,110}}),
    iconTransformation(extent={{-10,90},{10,110}})));
        Buildings.Fluid.Actuators.Dampers.Exponential vav(use_strokeTime=false, 
          redeclare package Medium = MediumA,
          m_flow_nominal=mCooAir_flow_nominal,
          dpDamper_nominal=20,
          allowFlowReversal=allowFlowReversal,
          dpFixed_nominal=130) "VAV box for room" annotation (Placement(
    transformation(
    extent={{-10,-10},{10,10}},
    rotation=90,
    origin={0,10})));

        Buildings.Fluid.Sensors.TemperatureTwoPort senTem(tau=0, 
          redeclare package Medium = MediumA,
          initType=Modelica.Blocks.Types.Init.InitialState,
          m_flow_nominal=mCooAir_flow_nominal,
          allowFlowReversal=allowFlowReversal) "Supply air temperature sensor"
          annotation (Placement(transformation(
    extent={{-10,10},{10,-10}},
    rotation=90,
    origin={0,40})));
        Buildings.Fluid.Sensors.VolumeFlowRate senVolFlo(
          redeclare package Medium = MediumA,
          initType=Modelica.Blocks.Types.Init.InitialState,
          m_flow_nominal=mCooAir_flow_nominal,
          allowFlowReversal=allowFlowReversal)
          "Supply air volumetric flow rate sensor" annotation (Placement(
    transformation(
    extent={{-10,10},{10,-10}},
    rotation=90,
    origin={0,80})));
      protected
        constant Modelica.Units.SI.SpecificHeatCapacity cpAir=Buildings.Utilities.Psychrometrics.Constants.cpAir
          "Air specific heat capacity";
        constant Modelica.Units.SI.SpecificHeatCapacity cpWatLiq=Buildings.Utilities.Psychrometrics.Constants.cpWatLiq
          "Water specific heat capacity";
    equation
        connect(
      vav.port_b, senTem.port_a) annotation (Line(points={{6.66134e-16,20},{
      0,20},{0,30},{-4.44089e-16,30}}, color={0,127,255}));
        connect(
      senTem.port_b, senVolFlo.port_a) annotation (Line(points={{0,50},{0,70},{-6.66134e-16,
                70}},                    color={0,127,255}));
        connect(
      senVolFlo.port_b, port_bAir) annotation (Line(points={{4.44089e-16,90},{0,
                90},{0,100}},                    color={0,127,255}));
        connect(
      vav.port_a, port_aAir) annotation (Line(points={{-5.55112e-16,0},{0,-100}},
              color={0,127,255}));
        annotation (Icon(graphics={
    Rectangle(
      extent={{-108.07,-16.1286},{93.93,-20.1286}},
      lineColor={0,0,0},
      fillPattern=FillPattern.HorizontalCylinder,
      fillColor={0,127,255},
      origin={-18.1286,6.07},
      rotation=90),
    Rectangle(
      extent={{100.8,-22},{128.8,-44}},
      lineColor={0,0,0},
      fillPattern=FillPattern.HorizontalCylinder,
      fillColor={192,192,192},
      origin={-32,-76.8},
      rotation=90),
    Rectangle(
      extent={{102.2,-11.6667},{130.2,-25.6667}},
      lineColor={0,0,0},
      fillPattern=FillPattern.HorizontalCylinder,
      fillColor={0,127,255},
      origin={-17.6667,-78.2},
      rotation=90),
    Polygon(
      points={{-12,32},{16,48},{16,46},{-12,30},{-12,32}},
      pattern=LinePattern.None,
      smooth=Smooth.None,
      fillColor={0,0,0},
      fillPattern=FillPattern.Solid,
      lineColor={0,0,0}),
    Line(points={{-100,80},{-38,80},{-38,38},{-10,38}}, color={255,255,0},
      thickness=1)}));
    end PartialVAVBox;

    end Ventilation;
  end Fluid;

  package HeatTransfer
  package IdealHeatingSystem
  model IdealHeatEmission
  parameter Real frad=0.3 "radiative fraction";
    parameter Real power=2000 "heating power";
  Modelica.Thermal.HeatTransfer.Interfaces.HeatPort_a heatPortCon
    "Heat port for convective heat transfer with room air temperature"
    annotation (Placement(transformation(extent={{-30,62},{-10,82}})));
  Modelica.Thermal.HeatTransfer.Interfaces.HeatPort_a heatPortRad
    "Heat port for radiative heat transfer with room radiation temperature"
    annotation (Placement(transformation(extent={{10,62},{30,82}})));
  Modelica.Blocks.Interfaces.RealInput y
    annotation (Placement(transformation(extent={{-140,-20},{-100,20}})));
  Modelica.Blocks.Math.Gain HeatingPower(k=power)
        annotation (Placement(transformation(extent={{-40,-10},{-20,10}})));
  Modelica.Blocks.Math.Gain convectiveGain(k=1 - frad)
    annotation (Placement(transformation(extent={{2,-60},{22,-40}})));
  Modelica.Blocks.Math.Gain radiativeGain(k=frad)
    annotation (Placement(transformation(extent={{2,-90},{22,-70}})));
      Modelica.Blocks.Nonlinear.Limiter limiter(uMax=1, uMin=0)
        annotation (Placement(transformation(extent={{-86,-10},{-66,10}})));
  Modelica.Blocks.Interfaces.RealOutput PowerOutput annotation (Placement(
        transformation(extent={{100,62},{122,84}}), iconTransformation(extent={{
            100,62},{122,84}})));
protected
  Modelica.Thermal.HeatTransfer.Sources.PrescribedHeatFlow preSumCon(final
      alpha=0)
    "Heat input into radiator from convective heat transfer"
    annotation (Placement(transformation(extent={{52,-60},{72,-40}})));
  Modelica.Thermal.HeatTransfer.Sources.PrescribedHeatFlow preSumRad(final
      alpha=0)
    "Heat input into radiator from radiative heat transfer"
    annotation (Placement(transformation(extent={{52,-90},{72,-70}})));
equation
  connect(preSumCon.port,heatPortCon)        annotation (Line(
      points={{72,-50},{80,-50},{80,40},{-20,40},{-20,72}},
      color={191,0,0}));
  connect(preSumRad.port,heatPortRad)         annotation (Line(
      points={{72,-80},{86,-80},{86,50},{20,50},{20,72}},
      color={191,0,0}));
  connect(preSumCon.Q_flow, convectiveGain.y)
    annotation (Line(points={{52,-50},{23,-50}}, color={0,0,127}));
  connect(radiativeGain.y, preSumRad.Q_flow)
    annotation (Line(points={{23,-80},{52,-80}}, color={0,0,127}));
      connect(HeatingPower.y, convectiveGain.u) annotation (Line(points={{-19,
              0},{-6,0},{-6,-50},{0,-50}}, color={0,0,127}));
      connect(HeatingPower.y, radiativeGain.u) annotation (Line(points={{-19,
              0},{-6,0},{-6,-80},{0,-80}}, color={0,0,127}));
      connect(y, limiter.u)
        annotation (Line(points={{-120,0},{-88,0}}, color={0,0,127}));
      connect(limiter.y, HeatingPower.u)
        annotation (Line(points={{-65,0},{-42,0}}, color={0,0,127}));
  connect(HeatingPower.y, PowerOutput) annotation (Line(points={{-19,0},{47.5,0},
          {47.5,73},{111,73}}, color={0,0,127}));
  annotation (Icon(graphics={
        Ellipse(
          extent={{-20,20},{20,-22}},
          fillColor={127,0,0},
          fillPattern=FillPattern.Solid,
          pattern=LinePattern.None),
        Ellipse(
          extent={{-20,20},{20,-22}},
          fillColor={127,0,0},
          fillPattern=FillPattern.Solid,
          pattern=LinePattern.None),
        Rectangle(
          extent={{-80,58},{80,-62}},
          lineColor={0,0,0},
          fillColor={127,0,0},
          fillPattern=FillPattern.Solid),
        Line(
          points={{-66,28},{66,28}}),
        Line(
          points={{-66,0},{66,0}}),
        Line(
          points={{-66,-32},{66,-32}}),
        Line(
          points={{-66,58},{-66,-62}}),
        Line(
          points={{66,58},{66,-62}})}));
end IdealHeatEmission;

  model IdealHeatingCooling
    "Ideal heating and cooling of a zone towards scheduled set points"
    parameter Real TSetHea[:, 2]=[0, 293.15]
      "Heating set point day schedule: time since midnight [s] and set point [K], repeated daily";
    parameter Real TSetCoo[:, 2]=[0, 300.15]
      "Cooling set point day schedule: time since midnight [s] and set point [K], repeated daily";
    parameter Modelica.Units.SI.HeatFlowRate QHea_flow_max=1e6 "Heating capacity";
    parameter Modelica.Units.SI.HeatFlowRate QCoo_flow_max=1e6 "Cooling capacity";
    parameter Real k=0.1 "Controller gain [1/K]";
    parameter Modelica.Units.SI.Time Ti=300 "Controller integral time";
    parameter Real frad=0 "Radiative fraction of the heat flow";
    Modelica.Thermal.HeatTransfer.Interfaces.HeatPort_a heatPortCon
      "Heat port for convective heat transfer with room air temperature"
      annotation (Placement(transformation(extent={{-30,62},{-10,82}})));
    Modelica.Thermal.HeatTransfer.Interfaces.HeatPort_a heatPortRad
      "Heat port for radiative heat transfer with room radiation temperature"
      annotation (Placement(transformation(extent={{10,62},{30,82}})));
    Modelica.Blocks.Interfaces.RealOutput QHea_flow(unit="W") "Heating power delivered"
      annotation (Placement(transformation(extent={{100,30},{120,50}})));
    Modelica.Blocks.Interfaces.RealOutput QCoo_flow(unit="W") "Cooling power delivered, positive when cooling"
      annotation (Placement(transformation(extent={{100,-50},{120,-30}})));
    Modelica.Blocks.Interfaces.RealOutput EHea(unit="J") "Heating energy delivered"
      annotation (Placement(transformation(extent={{100,10},{120,30}})));
    Modelica.Blocks.Interfaces.RealOutput ECoo(unit="J") "Cooling energy delivered"
      annotation (Placement(transformation(extent={{100,-30},{120,-10}})));
    Modelica.Blocks.Continuous.Integrator intHea(
      initType=Modelica.Blocks.Types.Init.InitialState, y_start=0) "Heating energy"
      annotation (Placement(transformation(extent={{70,10},{90,30}})));
    Modelica.Blocks.Continuous.Integrator intCoo(
      initType=Modelica.Blocks.Types.Init.InitialState, y_start=0) "Cooling energy"
      annotation (Placement(transformation(extent={{70,-30},{90,-10}})));
    Modelica.Blocks.Sources.CombiTimeTable heaSch(
      table=TSetHea,
      extrapolation=Modelica.Blocks.Types.Extrapolation.Periodic,
      smoothness=Modelica.Blocks.Types.Smoothness.LinearSegments) "Heating set point"
      annotation (Placement(transformation(extent={{-90,30},{-70,50}})));
    Modelica.Blocks.Sources.CombiTimeTable cooSch(
      table=TSetCoo,
      extrapolation=Modelica.Blocks.Types.Extrapolation.Periodic,
      smoothness=Modelica.Blocks.Types.Smoothness.LinearSegments) "Cooling set point"
      annotation (Placement(transformation(extent={{-90,-50},{-70,-30}})));
    Modelica.Blocks.Continuous.LimPID conHea(
      controllerType=Modelica.Blocks.Types.SimpleController.PI,
      k=k,
      Ti=Ti,
      yMax=1,
      yMin=0) "Heating controller"
      annotation (Placement(transformation(extent={{-40,30},{-20,50}})));
    Modelica.Blocks.Continuous.LimPID conCoo(
      controllerType=Modelica.Blocks.Types.SimpleController.PI,
      k=k,
      Ti=Ti,
      yMax=1,
      yMin=0) "Cooling controller, acting on the zone temperature above its set point"
      annotation (Placement(transformation(extent={{-40,-50},{-20,-30}})));
    Modelica.Thermal.HeatTransfer.Sensors.TemperatureSensor TAir "Zone air temperature"
      annotation (Placement(transformation(extent={{-90,-10},{-70,10}})));
  protected
    Modelica.Thermal.HeatTransfer.Sources.PrescribedHeatFlow preCon(final alpha=0)
      "Convective heat flow into the zone"
      annotation (Placement(transformation(extent={{40,20},{60,40}})));
    Modelica.Thermal.HeatTransfer.Sources.PrescribedHeatFlow preRad(final alpha=0)
      "Radiative heat flow into the zone"
      annotation (Placement(transformation(extent={{40,-20},{60,0}})));
  equation
    QHea_flow = conHea.y*QHea_flow_max;
    QCoo_flow = conCoo.y*QCoo_flow_max;
    intHea.u = QHea_flow;
    intCoo.u = QCoo_flow;
    EHea = intHea.y;
    ECoo = intCoo.y;
    preCon.Q_flow = (1 - frad)*(QHea_flow - QCoo_flow);
    preRad.Q_flow = frad*(QHea_flow - QCoo_flow);
    connect(TAir.port, heatPortCon)
      annotation (Line(points={{-90,0},{-96,0},{-96,56},{-20,56},{-20,72}}, color={191,0,0}));
    connect(heaSch.y[1], conHea.u_s)
      annotation (Line(points={{-69,40},{-42,40}}, color={0,0,127}));
    connect(TAir.T, conHea.u_m)
      annotation (Line(points={{-69,0},{-30,0},{-30,28}}, color={0,0,127}));
    connect(TAir.T, conCoo.u_s)
      annotation (Line(points={{-69,0},{-56,0},{-56,-40},{-42,-40}}, color={0,0,127}));
    connect(cooSch.y[1], conCoo.u_m)
      annotation (Line(points={{-69,-40},{-60,-40},{-60,-60},{-30,-60},{-30,-52}}, color={0,0,127}));
    connect(preCon.port, heatPortCon)
      annotation (Line(points={{60,30},{80,30},{80,56},{-20,56},{-20,72}}, color={191,0,0}));
    connect(preRad.port, heatPortRad)
      annotation (Line(points={{60,-10},{86,-10},{86,50},{20,50},{20,72}}, color={191,0,0}));
    annotation (Icon(graphics={
          Rectangle(
            extent={{-80,60},{80,-60}},
            lineColor={0,0,0},
            fillColor={255,255,255},
            fillPattern=FillPattern.Solid),
          Line(points={{-60,-20},{-20,20},{20,-20},{60,20}}, color={238,46,47}),
          Line(points={{-60,20},{-20,-20},{20,20},{60,-20}}, color={28,108,200})}));
  end IdealHeatingCooling;
    partial model PartialIdealHeatEmission
  parameter Real frad=0.3 "radiative fraction";
    parameter Real power=2000 "heating power";
  Modelica.Thermal.HeatTransfer.Interfaces.HeatPort_a heatPortCon
    "Heat port for convective heat transfer with room air temperature"
    annotation (Placement(transformation(extent={{-30,62},{-10,82}})));
  Modelica.Thermal.HeatTransfer.Interfaces.HeatPort_a heatPortRad
    "Heat port for radiative heat transfer with room radiation temperature"
    annotation (Placement(transformation(extent={{10,62},{30,82}})));
  Modelica.Blocks.Interfaces.RealInput y
    annotation (Placement(transformation(extent={{-140,-20},{-100,20}})));
  Modelica.Blocks.Math.Gain HeatingPower(k=power)
        annotation (Placement(transformation(extent={{-40,-10},{-20,10}})));
  Modelica.Blocks.Math.Gain convectiveGain(k=1 - frad)
    annotation (Placement(transformation(extent={{2,-60},{22,-40}})));
  Modelica.Blocks.Math.Gain radiativeGain(k=frad)
    annotation (Placement(transformation(extent={{2,-90},{22,-70}})));
      Modelica.Blocks.Nonlinear.Limiter limiter(uMax=1, uMin=0)
        annotation (Placement(transformation(extent={{-86,-10},{-66,10}})));
protected
  Modelica.Thermal.HeatTransfer.Sources.PrescribedHeatFlow preSumCon(final
      alpha=0)
    "Heat input into radiator from convective heat transfer"
    annotation (Placement(transformation(extent={{52,-60},{72,-40}})));
  Modelica.Thermal.HeatTransfer.Sources.PrescribedHeatFlow preSumRad(final
      alpha=0)
    "Heat input into radiator from radiative heat transfer"
    annotation (Placement(transformation(extent={{52,-90},{72,-70}})));
equation

  connect(preSumCon.port,heatPortCon)        annotation (Line(
      points={{72,-50},{80,-50},{80,40},{-20,40},{-20,72}},
      color={191,0,0}));
  connect(preSumRad.port,heatPortRad)         annotation (Line(
      points={{72,-80},{86,-80},{86,50},{20,50},{20,72}},
      color={191,0,0}));
  connect(preSumCon.Q_flow, convectiveGain.y)
    annotation (Line(points={{52,-50},{23,-50}}, color={0,0,127}));
  connect(radiativeGain.y, preSumRad.Q_flow)
    annotation (Line(points={{23,-80},{52,-80}}, color={0,0,127}));
      connect(HeatingPower.y, convectiveGain.u) annotation (Line(points={{-19,
              0},{-6,0},{-6,-50},{0,-50}}, color={0,0,127}));
      connect(HeatingPower.y, radiativeGain.u) annotation (Line(points={{-19,
              0},{-6,0},{-6,-80},{0,-80}}, color={0,0,127}));
      connect(y, limiter.u)
        annotation (Line(points={{-120,0},{-88,0}}, color={0,0,127}));
      connect(limiter.y, HeatingPower.u)
        annotation (Line(points={{-65,0},{-42,0}}, color={0,0,127}));
  annotation (Icon(graphics={
        Ellipse(
          extent={{-20,20},{20,-22}},
          fillColor={127,0,0},
          fillPattern=FillPattern.Solid,
          pattern=LinePattern.None),
        Ellipse(
          extent={{-20,20},{20,-22}},
          fillColor={127,0,0},
          fillPattern=FillPattern.Solid,
          pattern=LinePattern.None),
        Rectangle(
          extent={{-80,58},{80,-62}},
          lineColor={0,0,0},
          fillColor={127,0,0},
          fillPattern=FillPattern.Solid),
        Line(
          points={{-66,28},{66,28}}),
        Line(
          points={{-66,0},{66,0}}),
        Line(
          points={{-66,-32},{66,-32}}),
        Line(
          points={{-66,58},{-66,-62}}),
        Line(
          points={{66,58},{66,-62}})}));
end PartialIdealHeatEmission;
  end IdealHeatingSystem;

  partial model PartialPowerSensor
  parameter Integer n(min=1)=1 "Number of measured heat emissions";
  Modelica.Blocks.Math.Sum sum1(nin=n) "Sum of the measured heating power"
    annotation (Placement(transformation(extent={{-20,-10},{0,10}})));
  Modelica.Units.SI.Power power "Total heating power of the measured emissions";
equation
  power = sum1.y;
  annotation (Icon(graphics={
        Ellipse(
          extent={{-80,80},{80,-80}},
          lineColor={0,0,0},
          fillColor={245,245,245},
          fillPattern=FillPattern.Solid),
        Line(
          points={{0,0},{40,40}}),
        Text(
          extent={{-60,-40},{60,-70}},
          textString="W")}),
    Documentation(info="<html>
<p>
Sums the heating power of the ideal heat emissions that are wired to this sensor
through the data bus. The number of measured emissions is set through
<code>n</code> by the generated sensor model.
</p>
</html>"));
end PartialPowerSensor;
  end HeatTransfer;

  package BaseClasses
    package Containers
      partial model envelope

        annotation (
      Icon(
        coordinateSystem(preserveAspectRatio=true, extent={{-100,-100},{100,100}}),
          graphics={Rectangle(
            extent={{-100,100},{100,-100}},
            lineColor={238,46,47},
            fillColor={235,235,235},
            fillPattern=FillPattern.Solid),
              Polygon(
                points={{-56,14},{48,14},{32,42},{-44,42},{-56,14}},
                fillColor={207,138,69},
                fillPattern=FillPattern.Solid,
                pattern=LinePattern.None),
              Rectangle(
                extent={{-52,14},{44,-44}},
                fillColor={90,90,0},
                fillPattern=FillPattern.Forward,
                pattern=LinePattern.None),
              Rectangle(
                extent={{-40,-2},{-16,-20}},
                lineColor={238,46,47},
                fillColor={28,108,200},
                fillPattern=FillPattern.HorizontalCylinder),
              Rectangle(
                extent={{8,-2},{30,-20}},
                lineColor={238,46,47},
                fillColor={28,108,200},
                fillPattern=FillPattern.HorizontalCylinder)}));

      end envelope;

      partial model emission

      annotation (
      Icon(
        coordinateSystem(preserveAspectRatio=true, extent={{-100,-100},{100,100}}),
          graphics={Rectangle(
            extent={{-100,100},{100,-100}},
            fillColor={215,215,215},
            fillPattern=FillPattern.Forward,
                pattern=LinePattern.None,
                lineColor={215,215,215}),
              Rectangle(
                extent={{-76,60},{78,56}},
                pattern=LinePattern.None,
                fillColor={28,108,200},
                fillPattern=FillPattern.Forward),
              Rectangle(
                extent={{-74,-58},{74,-62}},
                pattern=LinePattern.None,
                fillColor={127,0,0},
                fillPattern=FillPattern.Forward),
              Rectangle(
                extent={{-54,70},{-36,-74}},
                lineColor={0,0,0},
                pattern=LinePattern.None,
                fillColor={0,0,0},
                fillPattern=FillPattern.Forward),
              Rectangle(
                extent={{-26,70},{-8,-74}},
                lineColor={0,0,0},
                pattern=LinePattern.None,
                fillColor={0,0,0},
                fillPattern=FillPattern.Forward),
              Rectangle(
                extent={{0,70},{18,-74}},
                lineColor={0,0,0},
                pattern=LinePattern.None,
                fillColor={0,0,0},
                fillPattern=FillPattern.Forward),
              Rectangle(
                extent={{26,70},{44,-74}},
                lineColor={0,0,0},
                pattern=LinePattern.None,
                fillColor={0,0,0},
                fillPattern=FillPattern.Forward),
              Line(
                points={{-76,54},{68,52},{70,54},{-190,72},{-178,18},{-238,48},{-198,10},
                    {-182,44}},
                color={0,0,0},
                pattern=LinePattern.None),
              Line(
                points={{-52,88},{16,74}},
                color={0,0,0},
                pattern=LinePattern.None),
              Line(
                points={{-168,66},{-138,28},{-66,78},{0,84},{-6,68},{-4,76},{14,88}},
                color={0,0,0},
                pattern=LinePattern.None),
              Ellipse(
                extent={{48,-50},{66,-68}},
                lineColor={0,0,0},
                pattern=LinePattern.None,
                fillColor={0,0,0},
                fillPattern=FillPattern.Forward)}));

      end emission;

      model distribution
      annotation (
      Icon(
        coordinateSystem(preserveAspectRatio=true, extent={{-100,-100},{100,100}}),
          graphics={Rectangle(
            extent={{-100,100},{100,-100}},
            fillColor={215,215,215},
            fillPattern=FillPattern.Solid,
                pattern=LinePattern.None),
              Rectangle(
                extent={{-6,22},{50,-22}},
                lineColor={0,0,0},
                pattern=LinePattern.None,
                fillColor={28,108,200},
                fillPattern=FillPattern.HorizontalCylinder),
              Rectangle(
                extent={{-36,70},{10,-76}},
                lineColor={0,0,0},
                pattern=LinePattern.None,
                fillColor={28,108,200},
                fillPattern=FillPattern.VerticalCylinder),
              Rectangle(
                extent={{-42,84},{16,68}},
                lineColor={0,0,0},
                pattern=LinePattern.None,
                fillColor={117,117,117},
                fillPattern=FillPattern.VerticalCylinder),
              Rectangle(
                extent={{-42,-70},{16,-86}},
                lineColor={0,0,0},
                pattern=LinePattern.None,
                fillColor={117,117,117},
                fillPattern=FillPattern.VerticalCylinder),
              Rectangle(
                extent={{46,28},{66,-28}},
                lineColor={0,0,0},
                pattern=LinePattern.None,
                fillColor={117,117,117},
                fillPattern=FillPattern.HorizontalCylinder)}));
      end distribution;

      model production
        annotation (
      Icon(
        coordinateSystem(preserveAspectRatio=true, extent={{-100,-100},{100,100}}),
          graphics={Rectangle(
            extent={{-100,100},{100,-100}},
                fillColor={215,215,215},
                fillPattern=FillPattern.Solid),
              Ellipse(
                extent={{-44,-36},{38,-66}},
                lineColor={0,0,0},
                fillColor={238,46,47},
                fillPattern=FillPattern.Sphere),
              Rectangle(
                extent={{-44,44},{38,-52}},
                lineColor={0,0,0},
                fillColor={238,46,47},
                fillPattern=FillPattern.VerticalCylinder),
              Ellipse(
                extent={{-44,60},{38,30}},
                lineColor={0,0,0},
                fillColor={238,46,47},
                fillPattern=FillPattern.Sphere)}));
      end production;

      model bus
        annotation (
      Icon(
        coordinateSystem(preserveAspectRatio=true, extent={{-100,-100},{100,100}}),
          graphics={Rectangle(
            extent={{-102,100},{100,-100}},
            lineColor={215,215,215},
            fillColor={215,215,215},
            fillPattern=FillPattern.Forward),
              Line(points={{-4,56},{-10,60},{-52,0}}, color={215,215,215}),
              Polygon(
                points={{-4,66},{-64,-38},{62,-38},{-4,66}},
                lineColor={255,255,0},
                fillColor={255,255,0},
                fillPattern=FillPattern.Forward),
              Polygon(
                points={{8,34},{-10,12},{4,-4},{-18,-32},{8,34}},
                lineColor={0,0,0},
                fillColor={0,0,0},
                fillPattern=FillPattern.Forward)}));
      end bus;

      model solar
        annotation (
      Icon(
        coordinateSystem(preserveAspectRatio=true, extent={{-100,-100},{100,100}}),
          graphics={Rectangle(
            extent={{-102,100},{100,-100}},
            lineColor={215,215,215},
            fillColor={215,215,215},
            fillPattern=FillPattern.Forward),
              Line(points={{-4,56},{-10,60},{-52,0}}, color={215,215,215}),
              Polygon(
                points={{-76,-48},{-28,67},{82,67},{33,-48},{-76,-48}},
                smooth=Smooth.None,
                fillColor={0,0,0},
                fillPattern=FillPattern.Forward,
                pattern=LinePattern.Dot,
                lineColor={28,108,200}),
              Polygon(
                points={{-65,-41},{-53,-15},{-30,-15},{-41,-41},{-65,-41}},
                smooth=Smooth.None,
                fillColor={6,13,150},
                fillPattern=FillPattern.Solid,
                pattern=LinePattern.None),
              Polygon(
                points={{-49,-5},{-37,21},{-14,21},{-25,-5},{-49,-5}},
                smooth=Smooth.None,
                fillColor={6,13,150},
                fillPattern=FillPattern.Solid,
                pattern=LinePattern.None),
              Polygon(
                points={{-34,29},{-22,55},{1,55},{-10,29},{-34,29}},
                smooth=Smooth.None,
                fillColor={6,13,150},
                fillPattern=FillPattern.Solid,
                pattern=LinePattern.None),
              Polygon(
                points={{-32,-41},{-20,-15},{3,-15},{-8,-41},{-32,-41}},
                smooth=Smooth.None,
                fillColor={6,13,150},
                fillPattern=FillPattern.Solid,
                pattern=LinePattern.None),
              Polygon(
                points={{-16,-5},{-4,21},{19,21},{8,-5},{-16,-5}},
                smooth=Smooth.None,
                fillColor={6,13,150},
                fillPattern=FillPattern.Solid,
                pattern=LinePattern.None),
              Polygon(
                points={{-1,31},{11,57},{34,57},{23,31},{-1,31}},
                smooth=Smooth.None,
                fillColor={6,13,150},
                fillPattern=FillPattern.Solid,
                pattern=LinePattern.None),
              Polygon(
                points={{1,-41},{13,-15},{36,-15},{25,-41},{1,-41}},
                smooth=Smooth.None,
                fillColor={6,13,150},
                fillPattern=FillPattern.Solid,
                pattern=LinePattern.None),
              Polygon(
                points={{17,-5},{29,21},{52,21},{41,-5},{17,-5}},
                smooth=Smooth.None,
                fillColor={6,13,150},
                fillPattern=FillPattern.Solid,
                pattern=LinePattern.None),
              Polygon(
                points={{32,31},{44,57},{67,57},{56,31},{32,31}},
                smooth=Smooth.None,
                fillColor={6,13,150},
                fillPattern=FillPattern.Solid,
                pattern=LinePattern.None)}));
      end solar;

      model ventilation
        annotation (
      Icon(
        coordinateSystem(preserveAspectRatio=true, extent={{-100,-100},{100,100}}),
          graphics={Rectangle(
            extent={{-102,100},{100,-100}},
            lineColor={215,215,215},
            fillColor={215,215,215},
            fillPattern=FillPattern.Forward),
              Line(points={{-4,56},{-10,60},{-52,0}}, color={215,215,215}),
              Ellipse(
                extent={{-62,66},{68,-66}},
                lineColor={28,108,200},
                fillColor={244,125,35},
                fillPattern=FillPattern.Solid),
              Ellipse(
                extent={{-50,54},{56,-54}},
                lineColor={28,108,200},
                fillColor={215,215,215},
                fillPattern=FillPattern.Solid),
              Polygon(
                points={{38,34},{2,12},{4,-16},{-32,-36},{38,34}},
                lineColor={28,108,200},
                fillColor={0,0,0},
                fillPattern=FillPattern.Forward),
              Polygon(
                points={{35,35},{-1,13},{1,-15},{-35,-35},{35,35}},
                lineColor={28,108,200},
                fillColor={0,0,0},
                fillPattern=FillPattern.Forward,
                origin={3,-1},
                rotation=-90)}));
      end ventilation;
    end Containers;
  end BaseClasses;
    package ThermalZones
  package BaseClasses
    partial model RoomHeatMassBalanceInf "Base model for a room"
      extends Buildings.ThermalZones.Detailed.BaseClasses.ConstructionRecords;

      replaceable package Medium =
        Modelica.Media.Interfaces.PartialMedium "Medium in the component"
          annotation (choicesAllMatching = true);

      constant Boolean homotopyInitialization = true "= true, use homotopy method"
        annotation(HideResult=true);

      parameter Integer nPorts=0 "Number of ports" annotation (Evaluate=true,
          Dialog(
          connectorSizing=true,
          tab="General",
          group="Ports"));
      Modelica.Fluid.Vessels.BaseClasses.VesselFluidPorts_b ports[nPorts](
          redeclare each package Medium = Medium) "Fluid inlets and outlets"
        annotation (Placement(transformation(
            extent={{-40,-10},{40,10}},
            origin={-260,-60},
            rotation=90), iconTransformation(
            extent={{-40,-10},{40,10}},
            rotation=90,
            origin={-150,-100})));
      final parameter Modelica.Units.SI.Volume V=AFlo*hRoo "Volume";
      parameter Modelica.Units.SI.Area AFlo "Floor area";
      parameter Modelica.Units.SI.Length hRoo "Average room height";
      parameter Real ACH(unit="1/h") = 0.15
      "Air change rate (1/h), by default the one of the IDEAS zones: n50 = 3 1/h divided by n50toAch = 20"annotation(Dialog(group="Air Infiltration"));
      parameter Real ventilationSchedule[:, 2] = [0, 0]
      "Day schedule of outdoor air brought in on top of the infiltration: time since midnight [s], mass flow rate [kg/s]"
      annotation(Dialog(group="Air Infiltration"));
      final parameter Modelica.Units.SI.MassFlowRate mInf_flow_nominal=
        max(ACH*V*1.2/3600 + max(ventilationSchedule[:, 2]), 1E-4)
        "Design outdoor air mass flow rate, sizing the resistance of the infiltration path";

      Modelica.Thermal.HeatTransfer.Interfaces.HeatPort_a heaPorAir
        "Heat port to air volume" annotation (Placement(transformation(extent={{-270,30},
                {-250,50}}),   iconTransformation(extent={{-20,-10},{0,10}})));
      Modelica.Thermal.HeatTransfer.Interfaces.HeatPort_a heaPorRad
        "Heat port for radiative heat gain and radiative temperature" annotation (
          Placement(transformation(extent={{-270,-10},{-250,10}}),
                    iconTransformation(extent={{-20,-48},{0,-28}})));
      ////////////////////////////////////////////////////////////////////////
      // Constructions
      Buildings.ThermalZones.Detailed.Constructions.Construction conExt[NConExt](
        final A=datConExt.A,
        final til=datConExt.til,
        final layers=datConExt.layers,
        final steadyStateInitial=datConExt.steadyStateInitial,
        final T_a_start=datConExt.T_a_start,
        final T_b_start=datConExt.T_b_start,
        final stateAtSurface_a=datConExt.stateAtSurface_a,
        final stateAtSurface_b=datConExt.stateAtSurface_b) if haveConExt
        "Heat conduction through exterior construction that have no window"
        annotation (Placement(transformation(extent={{288,100},{242,146}})));
      Buildings.ThermalZones.Detailed.Constructions.ConstructionWithWindow conExtWin[
        NConExtWin](
        final A=datConExtWin.A,
        final til=datConExtWin.til,
        final layers=datConExtWin.layers,
        final steadyStateInitial=datConExtWin.steadyStateInitial,
        final T_a_start=datConExtWin.T_a_start,
        final T_b_start=datConExtWin.T_b_start,
        final AWin=datConExtWin.AWin,
        final fFra=datConExtWin.fFra,
        final glaSys=datConExtWin.glaSys,
        each final homotopyInitialization=homotopyInitialization,
        each final linearizeRadiation=linearizeRadiation,
        each final steadyStateWindow=steadyStateWindow,
        final stateAtSurface_a=datConExtWin.stateAtSurface_a,
        final stateAtSurface_b=datConExtWin.stateAtSurface_b) if haveConExtWin
        "Heat conduction through exterior construction that have a window"
        annotation (Placement(transformation(extent={{280,44},{250,74}})));

      Buildings.ThermalZones.Detailed.Constructions.Construction conPar[NConPar](
        A=datConPar.A,
        til=datConPar.til,
        final layers=datConPar.layers,
        steadyStateInitial=datConPar.steadyStateInitial,
        T_a_start=datConPar.T_a_start,
        T_b_start=datConPar.T_b_start,
        final stateAtSurface_a=datConPar.stateAtSurface_a,
        final stateAtSurface_b=datConPar.stateAtSurface_b) if haveConPar
        "Heat conduction through partitions that have both sides inside the thermal zone"
        annotation (Placement(transformation(extent={{282,-122},{244,-84}})));

      Buildings.ThermalZones.Detailed.Constructions.Construction conBou[NConBou](
        A=datConBou.A,
        til=datConBou.til,
        final layers=datConBou.layers,
        steadyStateInitial=datConBou.steadyStateInitial,
        T_a_start=datConBou.T_a_start,
        T_b_start=datConBou.T_b_start,
        final stateAtSurface_a=datConBou.stateAtSurface_a,
        final stateAtSurface_b=datConBou.stateAtSurface_b) if haveConBou
        "Heat conduction through opaque constructions that have the boundary conditions of the other side exposed"
        annotation (Placement(transformation(extent={{282,-156},{242,-116}})));
      parameter Boolean linearizeRadiation=true
        "Set to true to linearize emissive power";

      parameter Boolean steadyStateWindow = false
        "Set to false to add thermal capacity at window, which generally leads to faster simulation"
        annotation (Dialog(tab="Dynamics", group="Glazing system"));
      ////////////////////////////////////////////////////////////////////////
      // Convection
      parameter Buildings.HeatTransfer.Types.InteriorConvection intConMod=Buildings.HeatTransfer.Types.InteriorConvection.Temperature
        "Convective heat transfer model for room-facing surfaces of opaque constructions"
        annotation (Dialog(group="Convective heat transfer"));
      parameter Modelica.Units.SI.CoefficientOfHeatTransfer hIntFixed=3.0
        "Constant convection coefficient for room-facing surfaces of opaque constructions"
        annotation (Dialog(group="Convective heat transfer", enable=(intConMod ==
              Buildings.HeatTransfer.Types.InteriorConvection.Fixed)));
      parameter Buildings.HeatTransfer.Types.ExteriorConvection extConMod=Buildings.HeatTransfer.Types.ExteriorConvection.TemperatureWind
        "Convective heat transfer model for exterior facing surfaces of opaque constructions"
        annotation (Dialog(group="Convective heat transfer"));
      parameter Modelica.Units.SI.CoefficientOfHeatTransfer hExtFixed=10.0
        "Constant convection coefficient for exterior facing surfaces of opaque constructions"
        annotation (Dialog(group="Convective heat transfer", enable=(extConMod ==
              Buildings.HeatTransfer.Types.ExteriorConvection.Fixed)));
      parameter Modelica.Units.SI.MassFlowRate m_flow_nominal(min=0) = V*1.2/3600
        "Nominal mass flow rate" annotation (Dialog(group="Nominal condition"));
      parameter Boolean sampleModel = false
        "Set to true to time-sample the model, which can give shorter simulation time if there is already time sampling in the system model"
        annotation (Evaluate=true, Dialog(tab="Experimental (may be changed in future releases)"));
      ////////////////////////////////////////////////////////////////////////
      // Control signals
      Modelica.Blocks.Interfaces.RealInput uWin[nConExtWin](
        each min=0, each max=1, each unit="1") if haveControllableWindow
        "Control signal for window state (used for electrochromic windows, removed otherwise)"
         annotation (Placement(
            transformation(extent={{-20,-20},{20,20}},   origin={-280,140}),
            iconTransformation(
            extent={{-16,-16},{16,16}},
            origin={-216,130})));

      ////////////////////////////////////////////////////////////////////////
      // Models for boundary conditions
      Modelica.Thermal.HeatTransfer.Interfaces.HeatPort_a surf_conBou[nConBou]
     if haveConBou "Heat port at surface b of construction conBou" annotation (
          Placement(transformation(extent={{-270,-190},{-250,-170}}),
            iconTransformation(extent={{50,-170},{70,-150}})));
      Modelica.Thermal.HeatTransfer.Interfaces.HeatPort_a surf_surBou[nSurBou]
     if haveSurBou "Heat port of surface that is connected to the room air"
        annotation (Placement(transformation(extent={{-270,-150},{-250,-130}}),
            iconTransformation(extent={{-48,-150},{-28,-130}})));
      Modelica.Blocks.Interfaces.RealInput qGai_flow[3](each unit="W/m2")
        "Radiant, convective and latent heat input into room (positive if heat gain)"
        annotation (Placement(transformation(extent={{-300,60},{-260,100}}),
            iconTransformation(extent={{-232,64},{-200,96}})));
      // Reassign the tilt since a construction that is declared as a ceiling of the
      // room model has an exterior-facing surface that is a floor
      Buildings.ThermalZones.Detailed.BaseClasses.ExteriorBoundaryConditions bouConExt(
        final nCon=nConExt,
        linearizeRadiation=linearizeRadiation,
        final conMod=extConMod,
        final conPar=datConExt,
        final hFixed=hExtFixed) if haveConExt
        "Exterior boundary conditions for constructions without a window"
        annotation (Placement(transformation(extent={{352,114},{382,144}})));
      // Reassign the tilt since a construction that is declared as a ceiling of the
      // room model has an exterior-facing surface that is a floor
      Buildings.ThermalZones.Detailed.BaseClasses.ExteriorBoundaryConditionsWithWindow
        bouConExtWin(
        final nCon=nConExtWin,
        final conPar=datConExtWin,
        linearizeRadiation=linearizeRadiation,
        final conMod=extConMod,
        final hFixed=hExtFixed) if haveConExtWin
        "Exterior boundary conditions for constructions with a window"
        annotation (Placement(transformation(extent={{352,44},{382,74}})));

      Buildings.HeatTransfer.Windows.BaseClasses.WindowRadiation conExtWinRad[
        NConExtWin](
        final AWin=(1 .- datConExtWin.fFra) .* datConExtWin.AWin,
        final N={size(datConExtWin[i].glaSys.glass, 1) for i in 1:NConExtWin},
        final tauGlaSol=datConExtWin.glaSys.glass.tauSol,
        final rhoGlaSol_a=datConExtWin.glaSys.glass.rhoSol_a,
        final rhoGlaSol_b=datConExtWin.glaSys.glass.rhoSol_b,
        final xGla=datConExtWin.glaSys.glass.x,
        final tauShaSol_a=datConExtWin.glaSys.shade.tauSol_a,
        final tauShaSol_b=datConExtWin.glaSys.shade.tauSol_b,
        final rhoShaSol_a=datConExtWin.glaSys.shade.rhoSol_a,
        final rhoShaSol_b=datConExtWin.glaSys.shade.rhoSol_b,
        final haveExteriorShade=datConExtWin.glaSys.haveExteriorShade,
        final haveInteriorShade=datConExtWin.glaSys.haveInteriorShade)
        if haveConExtWin "Model for solar radiation through shades and window"
        annotation (Placement(transformation(extent={{320,-24},{300,-4}})));

      Buildings.BoundaryConditions.WeatherData.Bus weaBus "Weather data"
        annotation (Placement(transformation(extent={{170,150},{190,170}}),
            iconTransformation(extent={{166,166},{192,192}})));

      replaceable
        Buildings.ThermalZones.Detailed.BaseClasses.PartialAirHeatMassBalance air
        constrainedby
        Buildings.ThermalZones.Detailed.BaseClasses.PartialAirHeatMassBalance(
        redeclare final package Medium = Medium,
        nPorts=nPorts + 2,
        final nConExt=nConExt,
        final nConExtWin=nConExtWin,
        final nConPar=nConPar,
        final nConBou=nConBou,
        final nSurBou=nSurBou,
        final datConExt=datConExt,
        final datConExtWin=datConExtWin,
        final datConPar=datConPar,
        final datConBou=datConBou,
        final surBou=surBou,
        final haveShade=haveShade,
        final V=V) "Convective heat and mass balance of air"
        annotation (Placement(transformation(extent={{40,-142},{64,-118}})));

      Buildings.ThermalZones.Detailed.BaseClasses.SolarRadiationExchange solRadExc(
        final nConExt=nConExt,
        final nConExtWin=nConExtWin,
        final nConPar=nConPar,
        final nConBou=nConBou,
        final nSurBou=nSurBou,
        final datConExt = datConExt,
        final datConExtWin = datConExtWin,
        final datConPar = datConPar,
        final datConBou = datConBou,
        final surBou = surBou,
        final is_floorConExt=is_floorConExt,
        final is_floorConExtWin=is_floorConExtWin,
        final is_floorConPar_a=is_floorConPar_a,
        final is_floorConPar_b=is_floorConPar_b,
        final is_floorConBou=is_floorConBou,
        final is_floorSurBou=is_floorSurBou,
        final tauGla={datConExtWin[i].glaSys.glass[size(datConExtWin[i].glaSys.glass, 1)].tauSol[1] for i in 1:NConExtWin})
        if haveConExtWin "Solar radiative heat exchange"
        annotation (Placement(transformation(extent={{-100,40},{-80,60}})));

      Buildings.ThermalZones.Detailed.BaseClasses.InfraredRadiationGainDistribution irRadGai(
        final nConExt=nConExt,
        final nConExtWin=nConExtWin,
        final nConPar=nConPar,
        final nConBou=nConBou,
        final nSurBou=nSurBou,
        final datConExt = datConExt,
        final datConExtWin = datConExtWin,
        final datConPar = datConPar,
        final datConBou = datConBou,
        final surBou = surBou,
        final haveShade=haveShade)
        "Distribution for infrared radiative heat gains (e.g., due to equipment and people)"
        annotation (Placement(transformation(extent={{-100,-40},{-80,-20}})));

      Buildings.ThermalZones.Detailed.BaseClasses.InfraredRadiationExchange irRadExc(
        final nConExt=nConExt,
        final nConExtWin=nConExtWin,
        final nConPar=nConPar,
        final nConBou=nConBou,
        final nSurBou=nSurBou,
        final datConExt = datConExt,
        final datConExtWin = datConExtWin,
        final datConPar = datConPar,
        final datConBou = datConBou,
        final surBou = surBou,
        final linearizeRadiation = linearizeRadiation,
        final homotopyInitialization = homotopyInitialization,
        final sampleModel = sampleModel)
        "Infrared radiative heat exchange"
        annotation (Placement(transformation(extent={{-100,0},{-80,20}})));

      Buildings.ThermalZones.Detailed.BaseClasses.RadiationTemperature radTem(
        final nConExt=nConExt,
        final nConExtWin=nConExtWin,
        final nConPar=nConPar,
        final nConBou=nConBou,
        final nSurBou=nSurBou,
        final datConExt=datConExt,
        final datConExtWin=datConExtWin,
        final datConPar=datConPar,
        final datConBou=datConBou,
        final surBou=surBou,
        final haveShade=haveShade) "Radiative temperature of the room"
        annotation (Placement(transformation(extent={{-100,-80},{-80,-60}})));

      Buildings.HeatTransfer.Windows.BaseClasses.ShadeRadiation shaRad[NConExtWin](
        final A=(1 .- datConExtWin.fFra) .* datConExtWin.AWin,
        final thisSideHasShade=haveInteriorShade,
        final absIR_air=datConExtWin.glaSys.shade.absIR_a,
        final absIR_glass={(datConExtWin[i].glaSys.glass[size(datConExtWin[i].glaSys.glass,
            1)].absIR_b) for i in 1:NConExtWin},
        final tauIR_air=tauIRSha_air,
        final tauIR_glass=tauIRSha_glass,
        each final linearize=linearizeRadiation,
        each final homotopyInitialization=homotopyInitialization) if haveShade
        "Radiation model for room-side window shade"
        annotation (Placement(transformation(extent={{-60,90},{-40,110}})));

      Buildings.Fluid.Sources.Outside souInf(
        redeclare package Medium = Medium,
        nPorts=1)
        "Outdoor air brought in, at the temperature, humidity and pressure of the weather data"
        annotation (Placement(transformation(extent={{4,-170},{18,-156}})));
      Buildings.Fluid.Sources.MassFlowSource_T sinInf(
        redeclare package Medium = Medium,
        use_m_flow_in=true,
        nPorts=1) "Sink drawing the infiltration and the scheduled ventilation out of the zone"
        annotation (Placement(transformation(extent={{2,-194},{20,-176}})));
      Buildings.Fluid.FixedResistances.PressureDrop resInf(
        redeclare package Medium = Medium,
        m_flow_nominal=mInf_flow_nominal,
        dp_nominal=5,
        from_dp=true,
        linearized=true)
        "Decouples the room pressure state from the outdoor pressure of the weather data"
        annotation (Placement(transformation(extent={{30,-170},{48,-156}})));
      Modelica.Blocks.Sources.CombiTimeTable venSch(
        table=ventilationSchedule,
        extrapolation=Modelica.Blocks.Types.Extrapolation.Periodic,
        smoothness=Modelica.Blocks.Types.Smoothness.ConstantSegments)
        "Scheduled outdoor air flow"
        annotation (Placement(transformation(extent={{-90,-210},{-70,-190}})));
      Modelica.Blocks.Sources.RealExpression airInfiltration(
        y=ACH*V*Medium.density(Medium.setState_pTX(weaBus.pAtm, heaPorAir.T, Medium.X_default))/3600 + venSch.y[1])
        "Outdoor air mass flow rate: infiltration at the density of the zone air, plus the scheduled ventilation"
        annotation (Placement(transformation(extent={{-60,-188},{-40,-168}})));
      Modelica.Blocks.Math.Gain sinInfFlow(final k=-1)
        "Mass flow rate drawn out of the zone by the sink"
        annotation (Placement(transformation(extent={{-30,-188},{-10,-168}})));
    protected
      final parameter Modelica.Units.SI.TransmissionCoefficient tauIRSha_air[
        NConExtWin]=datConExtWin.glaSys.shade.tauIR_a
        "Infrared transmissivity of shade for radiation coming from the exterior or the room"
        annotation (Dialog(group="Shading"));
      final parameter Modelica.Units.SI.TransmissionCoefficient tauIRSha_glass[
        NConExtWin]=datConExtWin.glaSys.shade.tauIR_b
        "Infrared transmissivity of shade for radiation coming from the glass"
        annotation (Dialog(group="Shading"));

      // If at least one glass layer in the room has mutiple states, then
      // set haveControllableWindow=true. In this case, the input connector for
      // the control signal will be enabled. Otherwise, it is removed.
      final parameter Boolean haveControllableWindow=
      Modelica.Math.BooleanVectors.anyTrue(
        {datConExtWin[i].glaSys.haveControllableWindow for i in 1:NConExtWin})
        "Flag, true if the windows allow multiple states, such as for electrochromic windows"
        annotation(Evaluate=true);

      final parameter Boolean haveExteriorShade[NConExtWin]=
        {datConExtWin[i].glaSys.haveExteriorShade for i in 1:NConExtWin}
        "Set to true if window has exterior shade (at surface a)"
        annotation (Dialog(group="Shading"));
      final parameter Boolean haveInteriorShade[NConExtWin]=
        {datConExtWin[i].glaSys.haveInteriorShade for i in 1:NConExtWin}
        "Set to true if window has interior shade (at surface b)"
        annotation (Dialog(group="Shading"));

      final parameter Boolean haveShade=
        Modelica.Math.BooleanVectors.anyTrue(haveExteriorShade[:]) or
        Modelica.Math.BooleanVectors.anyTrue(haveInteriorShade[:])
        "Set to true if the windows have a shade";

      final parameter Boolean is_floorConExt[NConExt]=
        datConExt.is_floor "Flag to indicate if floor for exterior constructions";
      final parameter Boolean is_floorConExtWin[NConExtWin]=
        datConExtWin.is_floor "Flag to indicate if floor for constructions";
      final parameter Boolean is_floorConPar_a[NConPar]=
        datConPar.is_floor "Flag to indicate if floor for constructions";
      final parameter Boolean is_floorConPar_b[NConPar]=
        datConPar.is_ceiling "Flag to indicate if floor for constructions";
      final parameter Boolean is_floorConBou[NConBou]=
        datConBou.is_floor
        "Flag to indicate if floor for constructions with exterior boundary conditions exposed to outside of room model";
      parameter Boolean is_floorSurBou[NSurBou]=
        surBou.is_floor
        "Flag to indicate if floor for constructions that are modeled outside of this room";

      Buildings.HeatTransfer.Windows.BaseClasses.ShadingSignal shaSig[NConExtWin](
          each final haveShade=haveShade) if haveConExtWin "Shading signal"
        annotation (Placement(transformation(extent={{-220,150},{-200,170}})));

      Buildings.ThermalZones.Detailed.BaseClasses.HeatGain heaGai(final AFlo=AFlo)
        "Model to convert internal heat gains"
        annotation (Placement(transformation(extent={{-220,70},{-200,90}})));

      Buildings.ThermalZones.Detailed.BaseClasses.RadiationAdapter radiationAdapter
        annotation (Placement(transformation(extent={{-180,120},{-160,140}})));
      Modelica.Blocks.Math.Add add
        annotation (Placement(transformation(extent={{-140,110},{-120,130}})));

      Modelica.Blocks.Math.Add sumJToWin[NConExtWin](
        each final k1=1,
        each final k2=1)
        if haveConExtWin
        "Sum of radiosity flows from room surfaces toward the window"
        annotation (Placement(transformation(extent={{-40,-30},{-20,-10}})));

      Buildings.HeatTransfer.Radiosity.RadiositySplitter radShaOut[NConExtWin]
        if haveConExtWin
        "Splitter for radiosity that strikes shading device or unshaded part of window"
        annotation (Placement(transformation(extent={{-100,120},{-80,140}})));

      Modelica.Blocks.Math.Sum sumJFroWin[NConExtWin](each nin=if haveShade then 2
             else 1)
        if haveConExtWin "Sum of radiosity fom window to room surfaces"
        annotation (Placement(transformation(extent={{-20,4},{-40,24}})));

      Modelica.Thermal.HeatTransfer.Sources.PrescribedTemperature TSha[NConExtWin]
        if haveShade "Temperature of shading device"
        annotation (Placement(transformation(extent={{-20,-78},{-40,-58}})));

    initial equation
      assert(homotopyInitialization, "In " + getInstanceName() +
        ": The constant homotopyInitialization has been modified from its default value. This constant will be removed in future releases.",
        level = AssertionLevel.warning);

    equation
      connect(conBou.opa_a, surf_conBou) annotation (Line(
          points={{282,-122.667},{282,-122},{288,-122},{288,-216},{-240,-216},{-240,
              -180},{-260,-180}},
          color={191,0,0},
          smooth=Smooth.None));
      connect(bouConExtWin.opa_a, conExtWin.opa_a) annotation (Line(
          points={{352,69},{280,69}},
          color={191,0,0},
          smooth=Smooth.None));
      connect(conExtWin.JInUns_a, bouConExtWin.JOutUns) annotation (Line(
          points={{280.5,60},{304,60},{304,58},{351.5,58}},
          color={0,0,0},
          smooth=Smooth.None));
      connect(bouConExtWin.JInUns, conExtWin.JOutUns_a) annotation (Line(
          points={{351.5,60},{316,60},{316,58},{280.5,58}},
          color={0,0,0},
          smooth=Smooth.None));
      connect(conExtWin.glaUns_a, bouConExtWin.glaUns) annotation (Line(
          points={{280,55},{352,55}},
          color={191,0,0},
          smooth=Smooth.None));
      connect(bouConExtWin.glaSha, conExtWin.glaSha_a) annotation (Line(
          points={{352,53},{280,53}},
          color={191,0,0},
          smooth=Smooth.None));
      connect(conExtWin.JInSha_a, bouConExtWin.JOutSha) annotation (Line(
          points={{280.5,51},{286,51},{286,52},{292,52},{292,49},{351.5,49}},
          color={0,0,0},
          smooth=Smooth.None));
      connect(bouConExtWin.JInSha, conExtWin.JOutSha_a) annotation (Line(
          points={{351.5,51},{290,51},{290,49},{280.5,49}},
          color={0,0,0},
          smooth=Smooth.None));
      connect(conExtWin.fra_a, bouConExtWin.fra) annotation (Line(
          points={{280,46},{352,46}},
          color={191,0,0},
          smooth=Smooth.None));
      connect(conExt.opa_a, bouConExt.opa_a) annotation (Line(
          points={{288,138.333},{334,138.333},{334,139},{352,139}},
          color={191,0,0},
          smooth=Smooth.None));
      connect(weaBus, bouConExtWin.weaBus) annotation (Line(
          points={{180,160},{400,160},{400,60.05},{378.15,60.05}},
          color={255,204,51},
          thickness=0.5,
          smooth=Smooth.None));
      connect(weaBus, bouConExt.weaBus) annotation (Line(
          points={{180,160},{400,160},{400,130},{378.15,130},{378.15,130.05}},
          color={255,204,51},
          thickness=0.5,
          smooth=Smooth.None));
      connect(bouConExtWin.QAbsSolSha_flow, conExtWinRad.QAbsExtSha_flow)
        annotation (Line(
          points={{351,62},{312,62},{312,46},{290,46},{290,-5},{299,-5}},
          color={0,0,127},
          smooth=Smooth.None));
      connect(bouConExtWin.inc, conExtWinRad.incAng) annotation (Line(
          points={{382.5,68},{390,68},{390,-15},{321.5,-15}},
          color={0,0,127},
          smooth=Smooth.None));
      connect(bouConExtWin.HDir, conExtWinRad.HDir) annotation (Line(
          points={{382.5,65},{388,65},{388,-10},{321.5,-10}},
          color={0,0,127},
          smooth=Smooth.None));
      connect(bouConExtWin.HDif, conExtWinRad.HDif) annotation (Line(
          points={{382.5,62},{392,62},{392,-6},{321.5,-6}},
          color={0,0,127},
          smooth=Smooth.None));
      connect(conExtWin.QAbsSha_flow, conExtWinRad.QAbsGlaSha_flow) annotation (
          Line(
          points={{261,43},{261,38},{260,38},{260,-12},{280,-12},{280,-13},{299,-13}},
          color={0,0,127},
          smooth=Smooth.None));
      connect(conExtWinRad.QAbsGlaUns_flow, conExtWin.QAbsUns_flow) annotation (
          Line(
          points={{299,-9},{284,-9},{284,-10},{268,-10},{268,36},{269,36},{269,43}},
          color={0,0,127},
          smooth=Smooth.None));
     // Connect statements from the model BaseClasses.MixedAir
      connect(conExt.opa_b, irRadExc.conExt) annotation (Line(
          points={{241.847,138.333},{160,138.333},{160,60},{-60,60},{-60,20},{-80,
              20},{-80,19.1667}},
          color={190,0,0},
          smooth=Smooth.None));
      connect(conExtWin.fra_b, irRadExc.conExtWinFra) annotation (Line(
          points={{249.9,46},{160,46},{160,60},{-60,60},{-60,10},{-79.9167,10}},
          color={191,0,0},
          smooth=Smooth.None));
      connect(conPar.opa_a, irRadExc.conPar_a) annotation (Line(
          points={{282,-90.3333},{288,-90.3333},{288,-106},{160,-106},{160,60},{
              -60,60},{-60,8},{-80,8},{-80,7.5},{-79.9167,7.5}},
          color={191,0,0},
          smooth=Smooth.None));
      connect(conPar.opa_b, irRadExc.conPar_b) annotation (Line(
          points={{243.873,-90.3333},{160,-90.3333},{160,60},{-60,60},{-60,5.83333},
              {-79.9167,5.83333}},
          color={191,0,0},
          smooth=Smooth.None));

      connect(conBou.opa_b, irRadExc.conBou) annotation (Line(
          points={{241.867,-122.667},{160,-122.667},{160,60},{-60,60},{-60,3.33333},
              {-79.9167,3.33333}},
          color={191,0,0},
          smooth=Smooth.None));

      connect(surf_surBou, irRadExc.conSurBou) annotation (Line(
          points={{-260,-140},{-232,-140},{-232,-210},{160,-210},{160,60},{-60,60},
              {-60,0.833333},{-79.9583,0.833333}},
          color={191,0,0},
          smooth=Smooth.None));
      connect(irRadGai.conExt, conExt.opa_b) annotation (Line(
          points={{-80,-20.8333},{-80,-20},{-60,-20},{-60,60},{160,60},{160,138.333},
              {241.847,138.333}},
          color={191,0,0},
          smooth=Smooth.None));
      connect(irRadGai.conExtWinFra, conExtWin.fra_b) annotation (Line(
          points={{-79.9167,-30},{-60,-30},{-60,60},{160,60},{160,46},{249.9,46}},
          color={191,0,0},
          smooth=Smooth.None));
      connect(irRadGai.conPar_a, conPar.opa_a) annotation (Line(
          points={{-79.9167,-32.5},{-60,-32.5},{-60,60},{160,60},{160,-106},{288,
              -106},{288,-90.3333},{282,-90.3333}},
          color={191,0,0},
          smooth=Smooth.None));
      connect(irRadGai.conPar_b, conPar.opa_b) annotation (Line(
          points={{-79.9167,-34.1667},{-60,-34.1667},{-60,60},{160,60},{160,-90.3333},
              {243.873,-90.3333}},
          color={191,0,0},
          smooth=Smooth.None));
      connect(irRadGai.conBou, conBou.opa_b) annotation (Line(
          points={{-79.9167,-36.6667},{-60,-36.6667},{-60,60},{160,60},{160,-122.667},
              {241.867,-122.667}},
          color={191,0,0},
          smooth=Smooth.None));
      connect(irRadGai.conSurBou, surf_surBou) annotation (Line(
          points={{-79.9583,-39.1667},{-60,-39.1667},{-60,60},{160,60},{160,-210},
              {-232,-210},{-232,-140},{-260,-140}},
          color={191,0,0},
          smooth=Smooth.None));

      connect(conExtWin.opa_b, irRadExc.conExtWin) annotation (Line(
          points={{249.9,69},{160,69},{160,60},{-60,60},{-60,16},{-80,16},{-80,17.5}},
          color={191,0,0},
          smooth=Smooth.None));
      connect(conExtWin.opa_b, irRadGai.conExtWin) annotation (Line(
          points={{249.9,69},{160,69},{160,60},{-60,60},{-60,-22},{-70,-22},{-70,-22.5},
              {-80,-22.5}},
          color={191,0,0},
          smooth=Smooth.None));

      connect(conExt.opa_b, solRadExc.conExt) annotation (Line(
          points={{241.847,138.333},{160,138.333},{160,60},{-80,60},{-80,59.1667}},
          color={190,0,0},
          smooth=Smooth.None));
      connect(conExtWin.fra_b, solRadExc.conExtWinFra) annotation (Line(
          points={{249.9,46},{160,46},{160,60},{-60,60},{-60,50},{-79.9167,50}},
          color={191,0,0},
          smooth=Smooth.None));
      connect(conPar.opa_a, solRadExc.conPar_a) annotation (Line(
          points={{282,-90.3333},{288,-90.3333},{288,-106},{160,-106},{160,60},{
              -60,60},{-60,48},{-79.9167,48},{-79.9167,47.5}},
          color={191,0,0},
          smooth=Smooth.None));
      connect(conPar.opa_b, solRadExc.conPar_b) annotation (Line(
          points={{243.873,-90.3333},{160,-90.3333},{160,60},{-60,60},{-60,46},{
              -70,46},{-70,45.8333},{-79.9167,45.8333}},
          color={191,0,0},
          smooth=Smooth.None));
      connect(conBou.opa_b, solRadExc.conBou) annotation (Line(
          points={{241.867,-122.667},{160,-122.667},{160,60},{-60,60},{-60,43.3333},
              {-79.9167,43.3333}},
          color={191,0,0},
          smooth=Smooth.None));
      connect(surf_surBou, solRadExc.conSurBou) annotation (Line(
          points={{-260,-140},{-232,-140},{-232,-210},{160,-210},{160,60},{-60,60},
              {-60,40},{-70,40},{-70,40.8333},{-79.9583,40.8333}},
          color={191,0,0},
          smooth=Smooth.None));
      connect(conExtWin.opa_b, solRadExc.conExtWin) annotation (Line(
          points={{249.9,69},{160,69},{160,60},{-60,60},{-60,57.5},{-80,57.5}},
          color={191,0,0},
          smooth=Smooth.None));
      connect(solRadExc.JInDifConExtWin, conExtWinRad.QTraDif_flow) annotation (
          Line(
          points={{-79.5833,53.3333},{20,53.3333},{20,-20},{299,-20}},
          color={0,0,127},
          smooth=Smooth.None));
      connect(solRadExc.HOutConExtWin,conExtWinRad.HRoo)  annotation (Line(
          points={{-79.5833,55},{10,55},{10,-34},{328,-34},{328,-21.6},{321.5,-21.6}},
          color={0,0,127},
          smooth=Smooth.None));
      connect(conExt.opa_b, radTem.conExt) annotation (Line(
          points={{241.847,138.333},{160,138.333},{160,60},{-60,60},{-60,-60.8333},
              {-80,-60.8333}},
          color={191,0,0},
          smooth=Smooth.None));
      connect(conExtWin.opa_b, radTem.conExtWin) annotation (Line(
          points={{249.9,69},{160,69},{160,60},{-60,60},{-60,-62.5},{-80,-62.5}},
          color={191,0,0},
          smooth=Smooth.None));
      connect(conExtWin.fra_b, radTem.conExtWinFra) annotation (Line(
          points={{249.9,46},{160,46},{160,60},{-60,60},{-60,-70},{-79.9167,-70}},
          color={191,0,0},
          smooth=Smooth.None));
      connect(conPar.opa_a, radTem.conPar_a) annotation (Line(
          points={{282,-90.3333},{288,-90.3333},{288,-106},{160,-106},{160,60},{
              -60,60},{-60,-72.5},{-79.9167,-72.5}},
          color={191,0,0},
          smooth=Smooth.None));
      connect(conPar.opa_b, radTem.conPar_b) annotation (Line(
          points={{243.873,-90.3333},{160,-90.3333},{160,60},{-60,60},{-60,-74.1667},
              {-79.9167,-74.1667}},
          color={191,0,0},
          smooth=Smooth.None));

      connect(conBou.opa_b, radTem.conBou) annotation (Line(
          points={{241.867,-122.667},{160,-122.667},{160,60},{-60,60},{-60,-76.6667},
              {-79.9167,-76.6667}},
          color={191,0,0},
          smooth=Smooth.None));

      connect(surf_surBou, radTem.conSurBou) annotation (Line(
          points={{-260,-140},{-232,-140},{-232,-210},{160,-210},{160,60},{-60,60},
              {-60,-79.1667},{-79.9583,-79.1667}},
          color={191,0,0},
          smooth=Smooth.None));

      connect(radTem.glaUns, conExtWin.glaUns_b) annotation (Line(
          points={{-80,-65},{-60,-65},{-60,60},{160,60},{160,55},{250,55}},
          color={191,0,0},
          smooth=Smooth.None));
      connect(radTem.glaSha, conExtWin.glaSha_b) annotation (Line(
          points={{-80,-66.6667},{-60,-66.6667},{-60,60},{160,60},{160,53},{250,
              53}},
          color={191,0,0},
          smooth=Smooth.None));

      connect(radTem.TRad, radiationAdapter.TRad) annotation (Line(
          points={{-100.417,-77.6667},{-144,-77.6667},{-144,-78},{-186,-78},{-186,
              130},{-182,130}},
          color={0,0,127},
          smooth=Smooth.None));
      connect(radiationAdapter.rad, heaPorRad)
                                         annotation (Line(
          points={{-170.2,120},{-170,120},{-170,114},{-226,114},{-226,4.44089e-16},
              {-260,4.44089e-16}},
          color={191,0,0},
          smooth=Smooth.None));

      connect(radiationAdapter.QRad_flow, add.u1) annotation (Line(
          points={{-159,130},{-150,130},{-150,126},{-142,126}},
          color={0,0,127},
          smooth=Smooth.None));
      connect(add.y, irRadGai.Q_flow) annotation (Line(
          points={{-119,120},{-116,120},{-116,-30},{-100.833,-30}},
          color={0,0,127},
          smooth=Smooth.None));
      connect(irRadExc.JOutConExtWin, sumJToWin.u1)
                                               annotation (Line(
          points={{-79.5833,15},{-50,15},{-50,-14},{-42,-14}},
          color={0,127,0},
          smooth=Smooth.None));
      connect(irRadGai.JOutConExtWin, sumJToWin.u2)
                                               annotation (Line(
          points={{-79.5833,-25},{-46,-25},{-46,-26},{-42,-26}},
          color={0,127,0},
          smooth=Smooth.None));
      connect(shaSig.y, radShaOut.u) annotation (Line(
          points={{-199,160},{-110,160},{-110,124},{-102,124}},
          color={0,0,127},
          smooth=Smooth.None));
      connect(shaSig.y, shaRad.u) annotation (Line(
          points={{-199,160},{-64,160},{-64,108},{-61,108}},
          color={0,0,127},
          smooth=Smooth.None));

      connect(sumJToWin.y, radShaOut.JIn)
                                     annotation (Line(
          points={{-19,-20},{0,-20},{0,148},{-106,148},{-106,136},{-101,136}},
          color={0,127,0},
          smooth=Smooth.None));
      connect(radShaOut.JOut_1, shaRad.JIn_air) annotation (Line(
          points={{-79,136},{-70,136},{-70,96},{-61,96}},
          color={0,127,0},
          smooth=Smooth.None));
      connect(radShaOut.JOut_2, conExtWin.JInUns_b) annotation (Line(
          points={{-79,124},{-20,124},{-20,58},{249.5,58}},
          color={0,127,0},
          smooth=Smooth.None));
      connect(shaRad.JOut_glass, conExtWin.JInSha_b) annotation (Line(
          points={{-39,96},{20,96},{20,72},{220,72},{220,49},{249.5,49}},
          color={0,127,0},
          smooth=Smooth.None));
      connect(conExtWin.JOutSha_b, shaRad.JIn_glass) annotation (Line(
          points={{249.5,51},{222,51},{222,70},{16,70},{16,92},{-39,92}},
          color={0,127,0},
          smooth=Smooth.None));

      connect(irRadExc.JInConExtWin, sumJFroWin.y) annotation (Line(
          points={{-79.5833,13.3333},{-46,13.3333},{-46,14},{-41,14}},
          color={0,127,0},
          smooth=Smooth.None));

      connect(shaRad.QSolAbs_flow, conExtWinRad.QAbsIntSha_flow) annotation (Line(
          points={{-50,89},{-50,86},{148,86},{148,-17},{299,-17}},
          color={0,0,127},
          smooth=Smooth.None));
      connect(sumJFroWin.u[1], conExtWin.JOutUns_b) annotation (Line(
          points={{-18,14},{164,14},{164,60},{249.5,60}},
          color={0,0,127},
          smooth=Smooth.None));
      connect(sumJFroWin.u[2], shaRad.JOut_air) annotation (Line(
          points={{-18,14},{-10,14},{-10,40},{-40,40},{-40,64},{-66,64},{-66,92},{
              -61,92}},
          color={0,127,0},
          smooth=Smooth.None));
      connect(radTem.sha, TSha.port) annotation (Line(
          points={{-80,-68.4167},{-64,-68.4167},{-64,-68},{-40,-68}},
          color={191,0,0},
          smooth=Smooth.None));
      connect(weaBus, souInf.weaBus);
      connect(souInf.ports[1], resInf.port_a);
      connect(resInf.port_b, air.ports[1]);
      connect(sinInf.ports[1], air.ports[2]);
      for i in 1:nPorts loop
        connect(ports[i],air. ports[i+2])
                                      annotation (Line(
          points={{-260,-60},{-218,-60},{-218,-206},{52,-206},{52,-141.9}},
          color={0,127,255},
          smooth=Smooth.None));
      end for;

      connect(air.conExt, conExt.opa_b) annotation (Line(
          points={{64,-119},{160,-119},{160,138.333},{241.847,138.333}},
          color={191,0,0},
          smooth=Smooth.None));
      connect(air.conExtWin, conExtWin.opa_b) annotation (Line(
          points={{64,-121},{160,-121},{160,69},{249.9,69}},
          color={191,0,0},
          smooth=Smooth.None));
      connect(air.glaUns, conExtWin.glaUns_b) annotation (Line(
          points={{64,-124},{160,-124},{160,55},{250,55}},
          color={191,0,0},
          smooth=Smooth.None));
      connect(air.glaSha, conExtWin.glaSha_b) annotation (Line(
          points={{64,-126},{160,-126},{160,53},{250,53}},
          color={191,0,0},
          smooth=Smooth.None));
      connect(air.conExtWinFra, conExtWin.fra_b) annotation (Line(
          points={{64.1,-130},{160,-130},{160,46},{249.9,46}},
          color={191,0,0},
          smooth=Smooth.None));
      connect(air.conPar_a, conPar.opa_a) annotation (Line(
          points={{64.1,-133},{160,-133},{160,-106},{288,-106},{288,-90.3333},{282,
              -90.3333}},
          color={191,0,0},
          smooth=Smooth.None));
      connect(air.conPar_b, conPar.opa_b) annotation (Line(
          points={{64.1,-135},{160,-135},{160,-90},{243.873,-90},{243.873,-90.3333}},
          color={191,0,0},
          smooth=Smooth.None));
      connect(air.conBou, conBou.opa_b) annotation (Line(
          points={{64.1,-138},{160,-138},{160,-122.667},{241.867,-122.667}},
          color={191,0,0},
          smooth=Smooth.None));
      connect(air.conSurBou, surf_surBou) annotation (Line(
          points={{64.05,-141},{160,-141},{160,-210},{-232,-210},{-232,-140},{-260,-140}},
          color={191,0,0},
          smooth=Smooth.None));
      connect(shaRad.QRadAbs_flow,air. QRadAbs_flow) annotation (Line(
          points={{-55,89},{-55,72},{4,72},{4,-125},{39.5,-125}},
          color={0,0,127},
          smooth=Smooth.None));

      connect(air.TSha, shaRad.TSha) annotation (Line(
          points={{39.5,-127},{2,-127},{2,70},{-45,70},{-45,89}},
          color={0,0,127},
          smooth=Smooth.None));

      connect(air.heaPorAir, heaPorAir) annotation (Line(
          points={{40,-130},{-10,-130},{-10,-88},{-200,-88},{-200,40},{-260,40}},
          color={191,0,0},
          smooth=Smooth.None));
      connect(air.TSha, TSha.T) annotation (Line(
          points={{39.5,-127},{2,-127},{2,-68},{-18,-68}},
          color={0,0,127},
          smooth=Smooth.None));

      connect(uWin, conExtWinRad.uSta) annotation (Line(points={{-280,140},{-240,
              140},{-240,180},{420,180},{420,-40},{305.2,-40},{305.2,-25.6}}, color=
             {0,0,127}));
      connect(qGai_flow,heaGai. qGai_flow) annotation (Line(
          points={{-280,80},{-222,80}},
          color={0,0,127},
          smooth=Smooth.None));
      connect(air.QCon_flow,heaGai. QCon_flow) annotation (Line(
          points={{39,-135},{-14,-135},{-14,-92},{-190,-92},{-190,80},{-198,80}},
          color={0,0,127},
          smooth=Smooth.None));
      connect(air.QLat_flow,heaGai. QLat_flow) annotation (Line(
          points={{39,-138},{-18,-138},{-18,-96},{-194,-96},{-194,74},{-198,74}},
          color={0,0,127},
          smooth=Smooth.None));
      connect(heaGai.QRad_flow, add.u2) annotation (Line(
          points={{-198,86},{-152,86},{-152,114},{-142,114}},
          color={0,0,127},
          smooth=Smooth.None));
      connect(conExtWinRad.QTraDir_flow, solRadExc.JInDirConExtWin) annotation (
          Line(points={{299,-23},{18,-23},{18,51.6667},{-79.5833,51.6667}}, color={
              0,0,127}));
      connect(airInfiltration.y, sinInfFlow.u) annotation (Line(points={{-39,-178},{-32,-178}}, color={0,0,127}));
      connect(sinInfFlow.y, sinInf.m_flow_in) annotation (Line(points={{-9,-178},{-4,-178},{-4,-177.8},{2,-177.8}}, color={0,0,127}));
      annotation (
        Diagram(coordinateSystem(preserveAspectRatio=false,extent={{-260,-220},{460,
                200}})),
            Icon(coordinateSystem(preserveAspectRatio=false,extent={{-200,-200},{200,
                200}}), graphics={
            Text(
              extent={{-104,210},{84,242}},
              textColor={0,0,255},
              fillColor={255,255,255},
              fillPattern=FillPattern.Solid,
              textString="%name"),
            Text(
              extent={{-220,100},{-144,68}},
              textColor={0,0,127},
              textString="q"),
            Text(
              extent={{-14,-160},{44,-186}},
              textColor={0,0,0},
              fillColor={61,61,61},
              fillPattern=FillPattern.Solid,
              textString="boundary"),
            Rectangle(
              extent={{-160,-160},{160,160}},
              lineColor={95,95,95},
              fillColor={95,95,95},
              fillPattern=FillPattern.Solid),
            Rectangle(
              extent={{-140,140},{140,-140}},
              pattern=LinePattern.None,
              lineColor={117,148,176},
              fillColor={170,213,255},
              fillPattern=FillPattern.Sphere),
            Rectangle(
              extent={{140,70},{160,-70}},
              lineColor={95,95,95},
              fillColor={255,255,255},
              fillPattern=FillPattern.Solid),
            Rectangle(
              extent={{146,70},{154,-70}},
              lineColor={95,95,95},
              fillColor={170,213,255},
              fillPattern=FillPattern.Solid),
            Text(
              extent={{-60,12},{-22,-10}},
              textColor={0,0,0},
              fillColor={61,61,61},
              fillPattern=FillPattern.Solid,
              textString="air"),
            Text(
              extent={{-72,-22},{-22,-50}},
              textColor={0,0,0},
              fillColor={61,61,61},
              fillPattern=FillPattern.Solid,
              textString="radiation"),
            Text(
              extent={{-104,-124},{-54,-152}},
              textColor={0,0,0},
              fillColor={61,61,61},
              fillPattern=FillPattern.Solid,
              textString="surface"),
            Text(
              extent={{-198,144},{-122,112}},
              textColor={0,0,127},
              textString="uWin"),
            Rectangle(
              extent={{-140,140},{140,-140}},
              lineColor={117,148,176},
              fillPattern=FillPattern.Solid,
              fillColor=DynamicSelect({170,213,255},
                min(1, max(0, (1-(heaPorAir.T-295.15)/10)))*{28,108,200}+
                min(1, max(0, (heaPorAir.T-295.15)/10))*{255,0,0})),
            Text(
              extent={{134,-84},{14,-134}},
              textColor={255,255,255},
              textString=DynamicSelect("", String(heaPorAir.T-273.15, format=".1f")))}),
        preferredView="info",
        defaultComponentName="roo");
    end RoomHeatMassBalanceInf;
  end BaseClasses;

  model ZoneScheduledVentilation
    "IDEAS zone with a day schedule of outdoor air brought in on top of the infiltration"
    extends IDEAS.Buildings.Components.Zone(nPorts=nPortsExt + 2);
    parameter Integer nPortsExt(min=0) = 0 "Fluid ports left to the ventilation system";
    parameter Real ventilationSchedule[:, 2] = [0, 0]
      "Day schedule of the outdoor air: time since midnight [s], mass flow rate [kg/s]";
    IDEAS.Fluid.Sources.MassFlowSource_WeatherData souVen(
      redeclare package Medium = Medium,
      use_m_flow_in=true,
      nPorts=1) "Outdoor air brought in, at the temperature and humidity of the weather data"
      annotation (Placement(transformation(extent={{-60,-90},{-40,-70}})));
    IDEAS.Fluid.Sources.Boundary_pT sinVen(redeclare package Medium = Medium, nPorts=1) "Air taken out"
      annotation (Placement(transformation(extent={{60,-90},{40,-70}})));
    Modelica.Blocks.Sources.CombiTimeTable venSch(
      table=ventilationSchedule,
      extrapolation=Modelica.Blocks.Types.Extrapolation.Periodic,
      smoothness=Modelica.Blocks.Types.Smoothness.ConstantSegments) "Scheduled outdoor air flow"
      annotation (Placement(transformation(extent={{-100,-80},{-80,-60}})));
  equation
    connect(venSch.y[1], souVen.m_flow_in) annotation (Line(points={{-79,-70},{-62,-70},{-62,-72}}, color={0,0,127}));
    connect(sim.weaDatBus, souVen.weaBus) annotation (Line(points={{-80,-80},{-60,-80}}, color={255,204,51}, thickness=0.5));
    connect(souVen.ports[1], ports[nPortsExt + 1]) annotation (Line(points={{-40,-80},{0,-80},{0,-100}}, color={0,127,255}));
    connect(sinVen.ports[1], ports[nPortsExt + 2]) annotation (Line(points={{40,-80},{0,-80},{0,-100}}, color={0,127,255}));
  end ZoneScheduledVentilation;

  model BoundaryWallOutdoorAir
    "IDEAS boundary wall whose outer surface follows the outdoor dry-bulb temperature (a raised floor over outdoor air)"
    extends IDEAS.Buildings.Components.BoundaryWall(final use_T_in=true);
    Modelica.Blocks.Sources.RealExpression TOut(y=sim.Te) "Outdoor dry-bulb temperature"
      annotation (Placement(transformation(extent={{-90,-50},{-70,-30}})));
  equation
    connect(TOut.y, T) annotation (Line(points={{-69,-40},{-60,-40},{-60,-30},{-110,-30}}, color={0,0,127}));
  end BoundaryWallOutdoorAir;

  model OutdoorAirBoundary
    "Holds a construction surface at the outdoor air temperature (a raised floor over ambient air)"
    Buildings.BoundaryConditions.WeatherData.Bus weaBus "Weather data";
    Modelica.Thermal.HeatTransfer.Interfaces.HeatPort_b port "Surface held at the outdoor air temperature";
    Buildings.HeatTransfer.Sources.PrescribedTemperature preTem;
  equation
    connect(weaBus.TDryBul, preTem.T);
    connect(preTem.port, port);
  end OutdoorAirBoundary;

  model ISO13790ZoneHVAC
    "ISO 13790 zone whose internal gains are given per floor area and scaled by its own floor area"
    extends AixLib.ThermalZones.ISO13790.Zone5R1C.ZoneHVAC(
      final intSenGai=intSenGaiFlo*AFlo,
      final intLatGai=intLatGaiFlo*AFlo);
    Modelica.Blocks.Interfaces.RealInput intSenGaiFlo(final unit="W/m2")
      "Internal sensible heat gains per floor area";
    Modelica.Blocks.Interfaces.RealInput intLatGaiFlo(final unit="W/m2")
      "Internal latent heat gains per floor area";
  end ISO13790ZoneHVAC;

  model MixedAirInf
    "Model of a room in which the air is completely mixed"
    extends Trano.ThermalZones.BaseClasses.RoomHeatMassBalanceInf(
    redeclare Buildings.ThermalZones.Detailed.BaseClasses.MixedAirHeatMassBalance air(
      final energyDynamics=energyDynamics,
      // The pressure starts in balance with the infiltration boundary: a fixed start value away from
      // the site pressure would blow the zone down (and cool it) in the first seconds.
      final massDynamics = if energyDynamics == Modelica.Fluid.Types.Dynamics.FixedInitial
        then Modelica.Fluid.Types.Dynamics.SteadyStateInitial else energyDynamics,
      final p_start=p_start,
      final T_start=T_start,
      final X_start=X_start,
      final C_start=C_start,
      final C_nominal=C_nominal,
      final mSenFac=mSenFac,
      final m_flow_nominal=m_flow_nominal,
      final homotopyInitialization=homotopyInitialization,
      final conMod=intConMod,
      final hFixed=hIntFixed,
      final use_C_flow = use_C_flow),
      datConExt(
        each T_a_start = T_start,
        each T_b_start = T_start),
      datConExtWin(
        each T_a_start = T_start,
        each T_b_start = T_start),
      datConBou(
        each T_a_start = T_start,
        each T_b_start = T_start),
      datConPar(
        each T_a_start = T_start,
        each T_b_start = T_start));

    ////////////////////////////////////////////////////////////////////////////
    // Media declaration. This is identical to
    // Buildings.Fluid.Interfaces.LumpedVolumeDeclarations, except
    // that the comments have been changed to avoid a confusion about
    // what energyDynamics refers to.
    replaceable package Medium =
      Modelica.Media.Interfaces.PartialMedium "Medium in the component"
        annotation (choicesAllMatching = true);

    // Ports
    parameter Boolean use_C_flow=false
      "Set to true to enable input connector for trace substance that is connected to room air"
      annotation (Dialog(group="Ports"));

    // Assumptions
    parameter Modelica.Fluid.Types.Dynamics energyDynamics=Modelica.Fluid.Types.Dynamics.DynamicFreeInitial
      "Type of energy balance for zone air: dynamic (3 initialization options) or steady state"
      annotation(Evaluate=true, Dialog(tab = "Dynamics", group="Zone air"));

    parameter Real mSenFac(min=1)=1
      "Factor for scaling the sensible thermal mass of the zone air volume"
      annotation(Dialog(tab="Dynamics", group="Zone air"));

    // Initialization
    parameter Medium.AbsolutePressure p_start = Medium.p_default
      "Start value of zone air pressure"
      annotation(Dialog(tab = "Initialization"));
    parameter Medium.Temperature T_start=Medium.T_default
      "Start value of zone air temperature"
      annotation(Dialog(tab = "Initialization"));
    parameter Medium.MassFraction X_start[Medium.nX](
         quantity=Medium.substanceNames) = Medium.X_default
      "Start value of zone air mass fractions m_i/m"
      annotation (Dialog(tab="Initialization", enable=Medium.nXi > 0));
    parameter Medium.ExtraProperty C_start[Medium.nC](
         quantity=Medium.extraPropertiesNames)=fill(0, Medium.nC)
      "Start value of zone air trace substances"
      annotation (Dialog(tab="Initialization", enable=Medium.nC > 0));
    parameter Medium.ExtraProperty C_nominal[Medium.nC](
         quantity=Medium.extraPropertiesNames) = fill(1E-2, Medium.nC)
      "Nominal value of zone air trace substances. (Set to typical order of magnitude.)"
     annotation (Dialog(tab="Initialization", enable=Medium.nC > 0));

    ////////////////////////////////////////////////////////////////////////////
    // Input connectors
    Modelica.Blocks.Interfaces.RealInput uSha[nConExtWin](each min=0, each max=1)
      if haveShade
      "Control signal for the shading device (removed if no shade is present)"
      annotation (Placement(transformation(extent={{-300,160},{-260,200}}),
          iconTransformation(extent={{-232,164},{-200,196}})));

    Modelica.Blocks.Interfaces.RealInput C_flow[Medium.nC] if use_C_flow
      "Trace substance mass flow rate added to the room air. Enable if use_C_flow = true"
      annotation (Placement(transformation(extent={{-300,-130},{-260,-90}}),
          iconTransformation(extent={{-232,12},{-200,44}})));

  equation
    connect(uSha, conExtWin.uSha) annotation (Line(
        points={{-280,180},{308,180},{308,62},{281,62}},
        color={0,0,127},
        smooth=Smooth.None));
    connect(uSha, bouConExtWin.uSha) annotation (Line(
        points={{-280,180},{308,180},{308,64},{351,64}},
        color={0,0,127},
        smooth=Smooth.None));
    connect(uSha, conExtWinRad.uSha) annotation (Line(
        points={{-280,180},{422,180},{422,-40},{310.2,-40},{310.2,-25.6}},
        color={0,0,127},
        smooth=Smooth.None));
    connect(irRadGai.uSha,uSha)
      annotation (Line(
        points={{-100.833,-22.5},{-110,-22.5},{-110,180},{-280,180}},
        color={0,0,127},
        smooth=Smooth.None));
    connect(uSha, radTem.uSha) annotation (Line(
        points={{-280,180},{-110,180},{-110,-62},{-100.833,-62},{-100.833,-62.5}},
        color={0,0,127},
        smooth=Smooth.None));
    connect(uSha, shaSig.u) annotation (Line(
        points={{-280,180},{-248,180},{-248,160},{-222,160}},
        color={0,0,127},
        smooth=Smooth.None));
    connect(air.uSha,uSha)  annotation (Line(
        points={{39.6,-120},{8,-120},{8,180},{-280,180}},
        color={0,0,127},
        smooth=Smooth.None));
    connect(C_flow, air.C_flow) annotation (Line(points={{-280,-110},{-200,-110},{
            -200,-114},{-200,-114},{-200,-202},{-18,-202},{-18,-141},{39,-141}},
          color={0,0,127}));
    annotation (
     Icon(coordinateSystem(preserveAspectRatio=false, extent={{-200,-200},
              {200,200}}), graphics={
          Text(
            extent={{-198,198},{-122,166}},
            textColor={0,0,127},
            textString="uSha"),
          Text(
            extent={{-190,44},{-128,14}},
            textColor={0,0,127},
            textString="C_flow",
            visible=use_C_flow)}));
  end MixedAirInf;
end ThermalZones;
package MPC "CasADi/IPOPT compatible RC models for model predictive control"
  connector RealInput = input Real "Real input signal (library independent, for CasADi export)";

package Zones "Single-zone RC models"
  model R1C1 "Ti model: one thermal capacity (1R1C + ground coupling)"
  parameter Real TGro(unit="K") = 283.15 "Ground temperature below the slab";
  Trano.MPC.RealInput TOut(unit="K") "Outdoor dry-bulb air temperature";
  Trano.MPC.RealInput HSol(unit="W/m2") "Total solar irradiance on the facade";

  parameter Real Ci(unit="J/K") = 66507500
    "Lumped zone heat capacity";
  parameter Real Ria(unit="K/W") = 0.01164483261
    "Indoor to outdoor air thermal resistance";
  parameter Real Rig(unit="K/W") = 0.02857142857
    "Indoor to ground thermal resistance";
  parameter Real gA(unit="m2") = 3
    "Effective solar aperture of the windows";
  parameter Real aE(unit="m2") = 0.4
    "Effective solar absorption area of the envelope";
  Trano.MPC.RealInput QInt(unit="W") "Internal heat gains (occupants, appliances, lighting)";
  Trano.MPC.RealInput QHea(unit="W") "Heating (> 0) or cooling (< 0) power, control input";
  Real Ti(unit="K", start=294.15, fixed=true)
    "Indoor air temperature";

  equation
  der(Ti) = ((TOut - Ti)/Ria + (TGro - Ti)/Rig + gA*HSol + aE*HSol + QInt + QHea)/Ci;
    annotation (Documentation(info="<html><p>Single state model where the whole zone thermal mass is lumped with the indoor air. Reference: Bacher, P. and Madsen, H. (2011), Identifying suitable models for the heat dynamics of buildings, Energy and Buildings 43(7).</p></html>"));
  end R1C1;

  model R3C2 "TiTe model: indoor air and envelope capacities (3R2C + ground coupling)"
  parameter Real TGro(unit="K") = 283.15 "Ground temperature below the slab";
  Trano.MPC.RealInput TOut(unit="K") "Outdoor dry-bulb air temperature";
  Trano.MPC.RealInput HSol(unit="W/m2") "Total solar irradiance on the facade";

  parameter Real Ci(unit="J/K") = 1507500
    "Indoor air and furniture heat capacity";
  parameter Real Ce(unit="J/K") = 65000000
    "Building envelope and thermal mass heat capacity";
  parameter Real Ria(unit="K/W") = 0.01789709172
    "Indoor to outdoor air thermal resistance (windows and ventilation)";
  parameter Real Rie(unit="K/W") = 0.007645483871
    "Indoor air to envelope thermal resistance";
  parameter Real Rea(unit="K/W") = 0.0164
    "Envelope to outdoor air thermal resistance";
  parameter Real Reg(unit="K/W") = 0.017
    "Envelope to ground thermal resistance";
  parameter Real gA(unit="m2") = 3
    "Effective solar aperture of the windows";
  parameter Real aE(unit="m2") = 0.4
    "Effective solar absorption area of the envelope";
  Trano.MPC.RealInput QInt(unit="W") "Internal heat gains (occupants, appliances, lighting)";
  Trano.MPC.RealInput QHea(unit="W") "Heating (> 0) or cooling (< 0) power, control input";
  Real Ti(unit="K", start=294.15, fixed=true)
    "Indoor air temperature";
  Real Te(unit="K", start=294.15, fixed=true)
    "Building envelope and thermal mass temperature";

  equation
  der(Ti) = ((Te - Ti)/Rie + (TOut - Ti)/Ria + gA*HSol + QInt + QHea)/Ci;
  der(Te) = ((Ti - Te)/Rie + (TOut - Te)/Rea + (TGro - Te)/Reg + aE*HSol)/Ce;
    annotation (Documentation(info="<html><p>Two states model: indoor air (Ti) and building envelope/thermal mass (Te). Windows and ventilation connect the indoor air directly to the outdoor. References: Bacher and Madsen (2011); Harb et al. (2016), Development and validation of grey-box models for forecasting the thermal response of occupied buildings, Energy and Buildings 117.</p></html>"));
  end R3C2;

  model R4C3 "TiTeTh model: indoor air, envelope and heat emitter capacities (4R3C + ground coupling)"
  parameter Real TGro(unit="K") = 283.15 "Ground temperature below the slab";
  Trano.MPC.RealInput TOut(unit="K") "Outdoor dry-bulb air temperature";
  Trano.MPC.RealInput HSol(unit="W/m2") "Total solar irradiance on the facade";

  parameter Real Ci(unit="J/K") = 1507500
    "Indoor air and furniture heat capacity";
  parameter Real Ce(unit="J/K") = 65000000
    "Building envelope and thermal mass heat capacity";
  parameter Real Ria(unit="K/W") = 0.01789709172
    "Indoor to outdoor air thermal resistance (windows and ventilation)";
  parameter Real Rie(unit="K/W") = 0.007645483871
    "Indoor air to envelope thermal resistance";
  parameter Real Rea(unit="K/W") = 0.0164
    "Envelope to outdoor air thermal resistance";
  parameter Real Reg(unit="K/W") = 0.017
    "Envelope to ground thermal resistance";
  parameter Real Ch(unit="J/K") = 163181.25
    "Heat emitter heat capacity";
  parameter Real Rih(unit="K/W") = 0.007353786051
    "Heat emitter to indoor air thermal resistance";
  parameter Real gA(unit="m2") = 3
    "Effective solar aperture of the windows";
  parameter Real aE(unit="m2") = 0.4
    "Effective solar absorption area of the envelope";
  Trano.MPC.RealInput QInt(unit="W") "Internal heat gains (occupants, appliances, lighting)";
  Trano.MPC.RealInput QHea(unit="W") "Heating (> 0) or cooling (< 0) power, control input";
  Real Ti(unit="K", start=294.15, fixed=true)
    "Indoor air temperature";
  Real Te(unit="K", start=294.15, fixed=true)
    "Building envelope and thermal mass temperature";
  Real Th(unit="K", start=294.15, fixed=true)
    "Heat emitter temperature";

  equation
  der(Ti) = ((Te - Ti)/Rie + (TOut - Ti)/Ria + (Th - Ti)/Rih + gA*HSol + QInt)/Ci;
  der(Te) = ((Ti - Te)/Rie + (TOut - Te)/Rea + (TGro - Te)/Reg + aE*HSol)/Ce;
  der(Th) = ((Ti - Th)/Rih + QHea)/Ch;
    annotation (Documentation(info="<html><p>Three states model: indoor air (Ti), envelope (Te) and heat emitter (Th). The heating power is injected into the emitter, which introduces the lag of radiators or floor heating. Reference: Bacher and Madsen (2011).</p></html>"));
  end R4C3;

  model ISO13790 "ISO 13790 5R1C network with a capacitive air node (5R2C)"
  parameter Real TGro(unit="K") = 283.15 "Ground temperature below the slab";
  Trano.MPC.RealInput TOut(unit="K") "Outdoor dry-bulb air temperature";
  Trano.MPC.RealInput HSol(unit="W/m2") "Total solar irradiance on the facade";

  parameter Real Ci(unit="J/K") = 1507500
    "Indoor air and furniture heat capacity";
  parameter Real Cm(unit="J/K") = 65000000
    "Building thermal mass heat capacity";
  parameter Real Hve(unit="W/K") = 41.875
    "Ventilation and infiltration heat transfer";
  parameter Real Hw(unit="W/K") = 14
    "Windows heat transfer coefficient";
  parameter Real His(unit="W/K") = 1552.5
    "Air to surface node coupling";
  parameter Real Hms(unit="W/K") = 2275
    "Surface to mass node coupling";
  parameter Real Hem(unit="W/K") = 30.40089087
    "Mass node to outdoor heat transfer";
  parameter Real Hg(unit="W/K") = 35
    "Mass node to ground heat transfer";
  parameter Real fIa(unit="1") = 0.5
    "Fraction of internal gains to the air node";
  parameter Real fSt(unit="1") = 0.441025641
    "Fraction of radiant gains to the surface node";
  parameter Real fM(unit="1") = 0.5555555556
    "Fraction of radiant gains to the mass node";
  parameter Real gA(unit="m2") = 3
    "Effective solar aperture of the windows";
  parameter Real aE(unit="m2") = 0.4
    "Effective solar absorption area of the envelope";
  Trano.MPC.RealInput QInt(unit="W") "Internal heat gains (occupants, appliances, lighting)";
  Trano.MPC.RealInput QHea(unit="W") "Heating (> 0) or cooling (< 0) power, control input";
  Real Ti(unit="K", start=294.15, fixed=true)
    "Indoor air temperature";
  Real Tm(unit="K", start=294.15, fixed=true)
    "Building thermal mass temperature";

  equation
  der(Ti) = (Hve*(TOut - Ti) + His*(((His*Ti + Hw*TOut + Hms*Tm + fSt*((1 - fIa)*QInt + gA*HSol + aE*HSol))/(His + Hw + Hms)) - Ti) + fIa*QInt + QHea)/Ci;
  der(Tm) = (Hms*(((His*Ti + Hw*TOut + Hms*Tm + fSt*((1 - fIa)*QInt + gA*HSol + aE*HSol))/(His + Hw + Hms)) - Tm) + Hem*(TOut - Tm) + Hg*(TGro - Tm) + fM*((1 - fIa)*QInt + gA*HSol + aE*HSol))/Cm;
    annotation (Documentation(info="<html><p>ISO 13790:2008 simple hourly method. The air node receives the capacity of the indoor air and furniture, which turns the original differential-algebraic 5R1C network into an explicit ODE. The massless surface node is eliminated analytically.</p></html>"));
  end ISO13790;

end Zones;
end MPC;


  annotation (uses(Buildings(version = "11.0.0"), Modelica(version = "4.0.0"),
      IDEAS(version="3.0.0")),
  Icon(graphics={  Rectangle(lineColor = {200, 200, 200}, fillColor = {248, 248, 248},
            fillPattern =                                                                            FillPattern.HorizontalCylinder, extent = {{-100, -100}, {100, 100}}, radius = 25), Rectangle(lineColor = {128, 128, 128}, extent = {{-100, -100}, {100, 100}}, radius = 25)}));
end Trano;



package FastModel "Building models for model predictive control: close to Buildings, translated into an explicit CasADi ODE"
  extends FastModel.Icons.Package;

  constant Real pi = 3.141592653589793;
  constant Real sigma(unit="W/(m2.K4)") = 5.670374419e-8 "Stefan-Boltzmann constant";
  constant Real cpWat(unit="J/(kg.K)") = 4184 "Specific heat capacity of water (Buildings.Media.Water)";
  constant Real rhoWat(unit="kg/m3") = 995.586 "Density of water (Buildings.Media.Water)";
  constant Real cpAir(unit="J/(kg.K)") = 1006 "Specific heat capacity of air";
  constant Real rhoAir(unit="kg/m3") = 1.2 "Density of air";

  package Icons "Icons"
    partial package Package "Package icon"
      annotation (Icon(coordinateSystem(preserveAspectRatio=false, extent={{-100,-100},{100,100}}), graphics={
          Rectangle(lineColor={200,200,200}, fillColor={248,248,248}, fillPattern=FillPattern.HorizontalCylinder,
            extent={{-100,-100},{100,100}}, radius=25),
          Rectangle(lineColor={128,128,128}, extent={{-100,-100},{100,100}}, radius=25)}));
    end Package;
  end Icons;

  package Types "Types and constants"
    package Tilt "Tilt of a surface, as Buildings.Types.Tilt [rad]"
      constant Real Ceiling = 0 "Ceiling or roof: the surface faces up";
      constant Real Wall = 1.5707963267948966 "Wall";
      constant Real Floor = 3.141592653589793 "Floor: the surface faces down";
    end Tilt;

    package EfficiencyCurves "Efficiency curves of boilers, as Buildings.Fluid.Types.EfficiencyCurves"
      constant Integer Constant = 1 "eta = a[1]";
      constant Integer Polynomial = 2 "eta = a[1] + a[2]*y + a[3]*y^2 + ...";
      constant Integer QuadraticLinear = 3 "eta = a[1] + a[2]*y + a[3]*y^2 + (a[4] + a[5]*y + a[6]*y^2)*T";
    end EfficiencyCurves;
  end Types;

  package Utilities "Smooth functions (after Buildings.Utilities.Math.Functions) and parameter computations"
    function regStep "Once continuously differentiable step from y2 (x < -x_small) to y1 (x > x_small)"
      input Real x;
      input Real y1;
      input Real y2;
      input Real x_small = 1e-5;
      output Real y;
    algorithm
      y := if x > x_small then y1 else if x < -x_small then y2 else (x/x_small)*((x/x_small)^2 - 3)*(y2 - y1)/4 + (y1 + y2)/2;
    end regStep;

    function smoothMax "Once continuously differentiable approximation of max(x1, x2)"
      input Real x1;
      input Real x2;
      input Real deltaX;
      output Real y;
    algorithm
      y := regStep(x1 - x2, x1, x2, deltaX);
    end smoothMax;

    function smoothMin "Once continuously differentiable approximation of min(x1, x2)"
      input Real x1;
      input Real x2;
      input Real deltaX;
      output Real y;
    algorithm
      y := regStep(x2 - x1, x1, x2, deltaX);
    end smoothMin;

    function smoothLimit "Once continuously differentiable limitation of x to [l, u]"
      input Real x;
      input Real l;
      input Real u;
      input Real deltaX;
      output Real y;
    algorithm
      y := smoothMin(smoothMax(x, l + deltaX, deltaX), u - deltaX, deltaX);
    end smoothLimit;

    function positivePart "Smooth max(x, 0): 0.5*(x + sqrt(x^2 + delta^2))"
      input Real x;
      input Real delta;
      output Real y;
    algorithm
      y := 0.5*(x + sqrt(x^2 + delta^2));
    end positivePart;

    function naturalConvection
      "Heat flow from a surface to the air q = A*c*|dT|^(4/3) (Buildings natural convection), smooth at dT = 0"
      input Real dT(unit="K") "Surface minus air temperature";
      input Real A(unit="m2") "Surface area";
      input Real cPos "Coefficient when the surface is warmer than the air";
      input Real cNeg "Coefficient when the surface is colder than the air";
      input Real dT0(unit="K") = 0.1 "Temperature difference below which the law is regularised";
      output Real Q_flow(unit="W");
    algorithm
      Q_flow := A*((cPos + cNeg)/2 + (cPos - cNeg)/2*dT/sqrt(dT^2 + dT0^2))*dT*(dT^2 + dT0^2)^(1/6);
    end naturalConvection;

    function convectionCoefficient
      "Natural convection coefficient of Buildings for a surface tilt: wall 1.3, ceiling 0.76/1.51, floor 1.51/0.76"
      input Real til(unit="rad") "Tilt: 0 for a ceiling, pi/2 for a wall, pi for a floor";
      input Boolean warmer "true: the coefficient when the surface is warmer than the air";
      output Real c;
    algorithm
      if abs(sin(til)) < 1e-6 and cos(til) > 0 then
        c := if warmer then 0.76 else 1.51;
      elseif abs(sin(til)) < 1e-6 and cos(til) < 0 then
        c := if warmer then 1.51 else 0.76;
      else
        c := 1.3;
      end if;
    end convectionCoefficient;

    function polynomialFit "Least-squares quartic c[1] + c[2]*x + ... + c[5]*x^4 through 10 points (x, y)"
      input Real x[10];
      input Real y[10];
      output Real c[5];
    protected
      Real A[5, 5];
      Real b[5];
      Real factor;
    algorithm
      // normal equations
      for i in 1:5 loop
        for j in 1:5 loop
          A[i, j] := sum(x[k]^(i + j - 2) for k in 1:10);
        end for;
        b[i] := sum(y[k]*x[k]^(i - 1) for k in 1:10);
      end for;
      // Gaussian elimination (the normal matrix is symmetric positive definite: no pivoting needed)
      for i in 1:5 loop
        for k in 1:5 loop
          if k > i then
            factor := A[k, i]/A[i, i];
            for j in 1:5 loop
              A[k, j] := A[k, j] - factor*A[i, j];
            end for;
            b[k] := b[k] - factor*b[i];
          end if;
        end for;
      end for;
      c := zeros(5);
      for m in 1:5 loop
        c[6 - m] := (b[6 - m] - sum((if j > 6 - m then A[6 - m, j]*c[j] else 0) for j in 1:5))/A[6 - m, 6 - m];
      end for;
    end polynomialFit;

    function equalPercentage
      "Equal-percentage valve characteristic with leakage (Buildings.Fluid.Actuators.BaseClasses.equalPercentage):
       linear below delta0/2, R^(y-1) above 1.5*delta0, a cubic Hermite joining them"
      input Real y "Opening";
      input Real R "Rangeability";
      input Real l "Leakage at y = 0";
      input Real delta0 "Width of the linear range near closure";
      output Real phi;
    protected
      Real x0 = delta0/2;
      Real x1 = 1.5*delta0;
      Real y0 = l + x0*(R^(delta0 - 1) - l)/delta0;
      Real s0 = (R^(delta0 - 1) - l)/delta0;
      Real y1 = R^(x1 - 1);
      Real s1 = log(R)*R^(x1 - 1);
      Real h;
      Real u;
    algorithm
      if y < x0 then
        phi := l + y*(R^(delta0 - 1) - l)/delta0;
      elseif y > x1 then
        phi := R^(y - 1);
      else
        h := x1 - x0;
        u := (y - x0)/h;
        phi := (2*u^3 - 3*u^2 + 1)*y0 + (u^3 - 2*u^2 + u)*h*s0 + (-2*u^3 + 3*u^2)*y1 + (u^3 - u^2)*h*s1;
      end if;
    end equalPercentage;

    function valveConductance
      "Conductance m_flow/dp of a valve with a fixed resistance in series, its flow law linearized as Buildings does
       (linearized=true): m_flow*m_flow_nominal = k^2*dp, 1/k^2 = 1/kFixed^2 + 1/(phi*Kv)^2"
      input Real phi "Valve characteristic";
      input Real m_flow_nominal(unit="kg/s");
      input Real dpValve_nominal(unit="Pa");
      input Real dpFixed_nominal(unit="Pa");
      output Real G(unit="kg/(s.Pa)");
    algorithm
      G := 1/(m_flow_nominal*(dpFixed_nominal/m_flow_nominal^2 + dpValve_nominal/(phi*m_flow_nominal)^2));
    end valveConductance;

    function quadraticFlow
      "Flow through a quadratic resistance (m_flow_nominal at dp_nominal), regularized below deltaM*m_flow_nominal"
      input Real dp(unit="Pa");
      input Real m_flow_nominal(unit="kg/s");
      input Real dp_nominal(unit="Pa");
      input Real deltaM = 0.1;
      output Real m_flow(unit="kg/s");
    algorithm
      m_flow := m_flow_nominal/sqrt(dp_nominal)*dp/(dp^2 + (deltaM^2*dp_nominal)^2)^0.25;
    end quadraticFlow;

    function timeOfDay "Seconds since midnight, without events"
      input Real t(unit="s");
      output Real tod(unit="s");
    algorithm
      tod := noEvent(t - 86400*floor(t/86400));
    end timeOfDay;

    function occupancy
      "1 between the pairs of instants of a day schedule {on, off, on, off, ...} [s] (Buildings OccupancySchedule
       with firstEntryOccupied), each change a smooth step over dt"
      input Real tod(unit="s") "Time of day";
      input Real schedule[:](each unit="s");
      input Real dt(unit="s") = 60;
      output Real y;
    algorithm
      y := 0;
      for k in 1:div(size(schedule, 1), 2) loop
        y := y + regStep(tod - schedule[2*k - 1], 1, 0, dt/2) - regStep(tod - schedule[2*k], 1, 0, dt/2);
      end for;
    end occupancy;

    function dayTable "Linear interpolation in a day table [time of day (s), value], repeated daily"
      input Real tod(unit="s");
      input Real table[:, 2];
      output Real y;
    protected
      Integer n = size(table, 1);
      Real w;
    algorithm
      y := table[1, 2];
      for i in 1:n - 1 loop
        if tod > table[i, 1] then
          w := min((tod - table[i, 1])/max(table[i + 1, 1] - table[i, 1], 1e-6), 1);
          y := table[i, 2] + w*(table[i + 1, 2] - table[i, 2]);
        end if;
      end for;
      if n > 1 and tod > table[n, 1] then
        y := table[n, 2] + (tod - table[n, 1])/(86400 + table[1, 1] - table[n, 1])*(table[1, 2] - table[n, 2]);
      end if;
    end dayTable;

    function polynomial "c[1] + c[2]*x + ... + c[n]*x^(n-1)"
      input Real c[:];
      input Real x;
      output Real y;
    algorithm
      y := sum(c[i]*x^(i - 1) for i in 1:size(c, 1));
    end polynomial;
  end Utilities;

  package Interfaces "Connectors"
    connector RealInput = input Real "Real input signal"
      annotation (Icon(coordinateSystem(preserveAspectRatio=true, extent={{-100,-100},{100,100}}), graphics={
          Polygon(lineColor={0,0,127}, fillColor={0,0,127}, fillPattern=FillPattern.Solid,
            points={{-100,100},{100,0},{-100,-100}})}));
    connector RealOutput = output Real "Real output signal"
      annotation (Icon(coordinateSystem(preserveAspectRatio=true, extent={{-100,-100},{100,100}}), graphics={
          Polygon(lineColor={0,0,127}, fillColor={255,255,255}, fillPattern=FillPattern.Solid,
            points={{-100,100},{100,0},{-100,-100}})}));

    connector HeatPort "Thermal port: temperature and heat flow rate into the component"
      Real T(unit="K") "Port temperature";
      flow Real Q_flow(unit="W") "Heat flow rate into the component";
      annotation (Icon(coordinateSystem(preserveAspectRatio=true, extent={{-100,-100},{100,100}}), graphics={
          Rectangle(extent={{-100,100},{100,-100}}, lineColor={191,0,0}, fillColor={191,0,0},
            fillPattern=FillPattern.Solid)}));
    end HeatPort;

    connector WaterInlet "Water inlet: mass flow rate into the component, temperature of the water crossing it"
      flow Real m_flow(unit="kg/s") "Mass flow rate into the component";
      Real T(unit="K") "Temperature of the water crossing the port (set by the component the water leaves)";
      RealOutput p(unit="Pa") "Pressure of the inlet node of the component (0 with set flows)";
      annotation (Icon(coordinateSystem(preserveAspectRatio=false, extent={{-100,-100},{100,100}}), graphics={
          Ellipse(extent={{-100,100},{100,-100}}, lineColor={0,127,255}, fillColor={0,127,255},
            fillPattern=FillPattern.Solid)}));
    end WaterInlet;

    connector WaterOutlet "Water outlet: mass flow rate into the component, temperature of the water crossing it"
      flow Real m_flow(unit="kg/s") "Mass flow rate into the component (negative when water leaves)";
      Real T(unit="K") "Temperature of the water crossing the port (set by the component)";
      RealInput p(unit="Pa") "Pressure of the inlet node of the component downstream";
      annotation (Icon(coordinateSystem(preserveAspectRatio=false, extent={{-100,-100},{100,100}}), graphics={
          Ellipse(extent={{-100,100},{100,-100}}, lineColor={0,127,255}, fillColor={0,127,255},
            fillPattern=FillPattern.Solid),
          Ellipse(extent={{-80,80},{80,-80}}, lineColor={0,127,255}, fillColor={255,255,255},
            fillPattern=FillPattern.Solid)}));
    end WaterOutlet;

    connector WeatherInputs "Weather data: inputs of building_mpc (from a weather file or a forecast)"
      RealInput TDryBul(unit="K") "Outdoor dry-bulb air temperature";
      RealInput TBlaSky(unit="K") "Black-body sky temperature";
      RealInput winSpe(unit="m/s") "Wind speed";
      RealInput winDir(unit="rad") "Wind direction, 0 from the north";
      RealInput HDirNor(unit="W/m2") "Direct normal irradiance";
      RealInput HDifHor(unit="W/m2") "Diffuse horizontal irradiance";
      RealInput HGloHor(unit="W/m2") "Global horizontal irradiance";
      annotation (Icon(coordinateSystem(preserveAspectRatio=false, extent={{-100,-100},{100,100}}), graphics={
          Rectangle(lineColor={255,204,51}, lineThickness=0.5, extent={{-20,-2},{20,2}}),
          Polygon(fillColor={255,215,136}, fillPattern=FillPattern.Solid,
            points={{-80,50},{80,50},{100,30},{80,-40},{60,-50},{-60,-50},{-80,-40},{-100,30}},
            smooth=Smooth.Bezier),
          Ellipse(fillPattern=FillPattern.Solid, extent={{-65,15},{-55,25}}),
          Ellipse(fillPattern=FillPattern.Solid, extent={{-5,15},{5,25}}),
          Ellipse(fillPattern=FillPattern.Solid, extent={{55,15},{65,25}}),
          Ellipse(fillPattern=FillPattern.Solid, extent={{-35,-25},{-25,-15}}),
          Ellipse(fillPattern=FillPattern.Solid, extent={{25,-25},{35,-15}})}));
    end WeatherInputs;

    connector WeatherBus "Weather data and solar position (source side)"
      RealOutput TDryBul(unit="K") "Outdoor dry-bulb air temperature";
      RealOutput TBlaSky(unit="K") "Black-body sky temperature";
      RealOutput winSpe(unit="m/s") "Wind speed";
      RealOutput winDir(unit="rad") "Wind direction, 0 from the north";
      RealOutput HDirNor(unit="W/m2") "Direct normal irradiance";
      RealOutput HDifHor(unit="W/m2") "Diffuse horizontal irradiance";
      RealOutput HGloHor(unit="W/m2") "Global horizontal irradiance";
      RealOutput lat(unit="rad") "Latitude";
      RealOutput decAng(unit="rad") "Solar declination";
      RealOutput solHouAng(unit="rad") "Solar hour angle";
      RealOutput cosZen "Cosine of the solar zenith angle";
      RealOutput F1 "Circumsolar brightening coefficient of the Perez model";
      RealOutput F2 "Horizon brightening coefficient of the Perez model";
      annotation (Icon(coordinateSystem(preserveAspectRatio=false, extent={{-100,-100},{100,100}}), graphics={
          Rectangle(lineColor={255,204,51}, lineThickness=0.5, extent={{-20,-2},{20,2}}),
          Polygon(fillColor={255,215,136}, fillPattern=FillPattern.Solid,
            points={{-80,50},{80,50},{100,30},{80,-40},{60,-50},{-60,-50},{-80,-40},{-100,30}},
            smooth=Smooth.Bezier),
          Ellipse(fillPattern=FillPattern.Solid, extent={{-65,15},{-55,25}}),
          Ellipse(fillPattern=FillPattern.Solid, extent={{-5,15},{5,25}}),
          Ellipse(fillPattern=FillPattern.Solid, extent={{55,15},{65,25}}),
          Ellipse(fillPattern=FillPattern.Solid, extent={{-35,-25},{-25,-15}}),
          Ellipse(fillPattern=FillPattern.Solid, extent={{25,-25},{35,-15}})}));
    end WeatherBus;

    connector WeatherBusIn "Weather data and solar position (receiving side)"
      RealInput TDryBul(unit="K") "Outdoor dry-bulb air temperature";
      RealInput TBlaSky(unit="K") "Black-body sky temperature";
      RealInput winSpe(unit="m/s") "Wind speed";
      RealInput winDir(unit="rad") "Wind direction, 0 from the north";
      RealInput HDirNor(unit="W/m2") "Direct normal irradiance";
      RealInput HDifHor(unit="W/m2") "Diffuse horizontal irradiance";
      RealInput HGloHor(unit="W/m2") "Global horizontal irradiance";
      RealInput lat(unit="rad") "Latitude";
      RealInput decAng(unit="rad") "Solar declination";
      RealInput solHouAng(unit="rad") "Solar hour angle";
      RealInput cosZen "Cosine of the solar zenith angle";
      RealInput F1 "Circumsolar brightening coefficient of the Perez model";
      RealInput F2 "Horizon brightening coefficient of the Perez model";
      annotation (Icon(coordinateSystem(preserveAspectRatio=false, extent={{-100,-100},{100,100}}), graphics={
          Rectangle(lineColor={255,204,51}, lineThickness=0.5, extent={{-20,-2},{20,2}}),
          Polygon(fillColor={255,215,136}, fillPattern=FillPattern.Solid,
            points={{-80,50},{80,50},{100,30},{80,-40},{60,-50},{-60,-50},{-80,-40},{-100,30}},
            smooth=Smooth.Bezier),
          Ellipse(fillPattern=FillPattern.Solid, extent={{-65,15},{-55,25}}),
          Ellipse(fillPattern=FillPattern.Solid, extent={{-5,15},{5,25}}),
          Ellipse(fillPattern=FillPattern.Solid, extent={{55,15},{65,25}}),
          Ellipse(fillPattern=FillPattern.Solid, extent={{-35,-25},{-25,-15}}),
          Ellipse(fillPattern=FillPattern.Solid, extent={{25,-25},{35,-15}})}));
    end WeatherBusIn;

    connector SurfaceBus "A surface of a zone, surface side: heat exchanges, properties, weather"
      HeatPort con "Convection with the zone air (at the air temperature)";
      HeatPort rad "Long-wave and solar exchange with the room (at the surface temperature)";
      RealOutput A(unit="m2") "Area seen from the room";
      RealOutput epsLw "Long-wave emissivity of the room side";
      RealOutput absSol "Solar absorptance of the room side (diffuse)";
      RealOutput tauSol "Solar transmittance back to the outside (windows)";
      RealOutput isFloor "1 for a floor, which receives the transmitted direct radiation first";
      RealOutput QTraDir(unit="W") "Direct solar radiation transmitted into the room (windows)";
      RealOutput QTraDif(unit="W") "Diffuse solar radiation transmitted into the room (windows)";
      RealInput hConInt(unit="W/(m2.K)") "Fixed interior convection coefficient, 0 for the natural convection law";
      RealInput hConExt(unit="W/(m2.K)") "Fixed exterior convection coefficient, 0 for the wind-dependent law";
      WeatherBusIn wea "Weather";
      annotation (Icon(coordinateSystem(preserveAspectRatio=false, extent={{-100,-100},{100,100}}), graphics={
          Rectangle(lineColor={255,204,51}, lineThickness=0.5, extent={{-20,-2},{20,2}}),
          Polygon(fillColor={255,215,136}, fillPattern=FillPattern.Solid,
            points={{-80,50},{80,50},{100,30},{80,-40},{60,-50},{-60,-50},{-80,-40},{-100,30}},
            smooth=Smooth.Bezier),
          Ellipse(fillPattern=FillPattern.Solid, extent={{-65,15},{-55,25}}),
          Ellipse(fillPattern=FillPattern.Solid, extent={{-5,15},{5,25}}),
          Ellipse(fillPattern=FillPattern.Solid, extent={{55,15},{65,25}}),
          Ellipse(fillPattern=FillPattern.Solid, extent={{-35,-25},{-25,-15}}),
          Ellipse(fillPattern=FillPattern.Solid, extent={{25,-25},{35,-15}})}));
    end SurfaceBus;

    connector ZoneSurfaceBus "A surface of a zone, zone side"
      HeatPort con "Convection with the zone air (at the air temperature)";
      HeatPort rad "Long-wave and solar exchange with the room (at the surface temperature)";
      RealInput A(unit="m2") "Area seen from the room";
      RealInput epsLw "Long-wave emissivity of the room side";
      RealInput absSol "Solar absorptance of the room side (diffuse)";
      RealInput tauSol "Solar transmittance back to the outside (windows)";
      RealInput isFloor "1 for a floor, which receives the transmitted direct radiation first";
      RealInput QTraDir(unit="W") "Direct solar radiation transmitted into the room (windows)";
      RealInput QTraDif(unit="W") "Diffuse solar radiation transmitted into the room (windows)";
      RealOutput hConInt(unit="W/(m2.K)") "Fixed interior convection coefficient, 0 for the natural convection law";
      RealOutput hConExt(unit="W/(m2.K)") "Fixed exterior convection coefficient, 0 for the wind-dependent law";
      WeatherBus wea "Weather";
      annotation (Icon(coordinateSystem(preserveAspectRatio=false, extent={{-100,-100},{100,100}}), graphics={
          Rectangle(lineColor={255,204,51}, lineThickness=0.5, extent={{-20,-2},{20,2}}),
          Polygon(fillColor={255,215,136}, fillPattern=FillPattern.Solid,
            points={{-80,50},{80,50},{100,30},{80,-40},{60,-50},{-60,-50},{-80,-40},{-100,30}},
            smooth=Smooth.Bezier),
          Ellipse(fillPattern=FillPattern.Solid, extent={{-65,15},{-55,25}}),
          Ellipse(fillPattern=FillPattern.Solid, extent={{-5,15},{5,25}}),
          Ellipse(fillPattern=FillPattern.Solid, extent={{55,15},{65,25}}),
          Ellipse(fillPattern=FillPattern.Solid, extent={{-35,-25},{-25,-15}}),
          Ellipse(fillPattern=FillPattern.Solid, extent={{25,-25},{35,-15}})}));
    end ZoneSurfaceBus;

    connector ControlInput "A control of building_mpc: input between its bounds (a decision of the MPC)"
      RealInput y(min=0, max=1, unit="1") "Control signal, 0 to 1";
      annotation (Icon(coordinateSystem(preserveAspectRatio=true, extent={{-100,-100},{100,100}}), graphics={
          Polygon(lineColor={0,0,127}, fillColor={0,0,127}, fillPattern=FillPattern.Solid,
            points={{-100,100},{100,0},{-100,-100}})}));
    end ControlInput;

    connector ControlSignal "Control signal of a component (receiving side)"
      RealInput y(unit="1") "Control signal, 0 to 1";
      annotation (Icon(coordinateSystem(preserveAspectRatio=true, extent={{-100,-100},{100,100}}), graphics={
          Polygon(lineColor={0,0,127}, fillColor={0,0,127}, fillPattern=FillPattern.Solid,
            points={{-100,100},{100,0},{-100,-100}})}));
    end ControlSignal;

    connector GainInputs "Internal gains per floor area: inputs (from an occupancy schedule)"
      RealInput QCon(unit="W/m2") "Convective internal gains per floor area";
      RealInput QRad(unit="W/m2") "Radiant internal gains per floor area";
      annotation (Icon(coordinateSystem(preserveAspectRatio=false, extent={{-100,-100},{100,100}}), graphics={
          Rectangle(lineColor={255,204,51}, lineThickness=0.5, extent={{-20,-2},{20,2}}),
          Polygon(fillColor={255,215,136}, fillPattern=FillPattern.Solid,
            points={{-80,50},{80,50},{100,30},{80,-40},{60,-50},{-60,-50},{-80,-40},{-100,30}},
            smooth=Smooth.Bezier),
          Ellipse(fillPattern=FillPattern.Solid, extent={{-65,15},{-55,25}}),
          Ellipse(fillPattern=FillPattern.Solid, extent={{-5,15},{5,25}}),
          Ellipse(fillPattern=FillPattern.Solid, extent={{55,15},{65,25}}),
          Ellipse(fillPattern=FillPattern.Solid, extent={{-35,-25},{-25,-15}}),
          Ellipse(fillPattern=FillPattern.Solid, extent={{25,-25},{35,-15}})}));
    end GainInputs;

    connector OccupancyInputs "Internal gains of a zone: inputs of building_mpc"
      GainInputs gai "Internal gains per floor area";
      annotation (Icon(coordinateSystem(preserveAspectRatio=false, extent={{-100,-100},{100,100}}), graphics={
          Rectangle(lineColor={255,204,51}, lineThickness=0.5, extent={{-20,-2},{20,2}}),
          Polygon(fillColor={255,215,136}, fillPattern=FillPattern.Solid,
            points={{-80,50},{80,50},{100,30},{80,-40},{60,-50},{-60,-50},{-80,-40},{-100,30}},
            smooth=Smooth.Bezier),
          Ellipse(fillPattern=FillPattern.Solid, extent={{-65,15},{-55,25}}),
          Ellipse(fillPattern=FillPattern.Solid, extent={{-5,15},{5,25}}),
          Ellipse(fillPattern=FillPattern.Solid, extent={{55,15},{65,25}}),
          Ellipse(fillPattern=FillPattern.Solid, extent={{-35,-25},{-25,-15}}),
          Ellipse(fillPattern=FillPattern.Solid, extent={{25,-25},{35,-15}})}));
    end OccupancyInputs;

    connector Gains "Internal gains per floor area (receiving side)"
      RealInput QCon(unit="W/m2") "Convective internal gains per floor area";
      RealInput QRad(unit="W/m2") "Radiant internal gains per floor area";
      annotation (Icon(coordinateSystem(preserveAspectRatio=false, extent={{-100,-100},{100,100}}), graphics={
          Rectangle(lineColor={255,204,51}, lineThickness=0.5, extent={{-20,-2},{20,2}}),
          Polygon(fillColor={255,215,136}, fillPattern=FillPattern.Solid,
            points={{-80,50},{80,50},{100,30},{80,-40},{60,-50},{-60,-50},{-80,-40},{-100,30}},
            smooth=Smooth.Bezier),
          Ellipse(fillPattern=FillPattern.Solid, extent={{-65,15},{-55,25}}),
          Ellipse(fillPattern=FillPattern.Solid, extent={{-5,15},{5,25}}),
          Ellipse(fillPattern=FillPattern.Solid, extent={{55,15},{65,25}}),
          Ellipse(fillPattern=FillPattern.Solid, extent={{-35,-25},{-25,-15}}),
          Ellipse(fillPattern=FillPattern.Solid, extent={{25,-25},{35,-15}})}));
    end Gains;

    connector GainOutputs "Internal gains per floor area (source side)"
      RealOutput QCon(unit="W/m2") "Convective internal gains per floor area";
      RealOutput QRad(unit="W/m2") "Radiant internal gains per floor area";
      annotation (Icon(coordinateSystem(preserveAspectRatio=false, extent={{-100,-100},{100,100}}), graphics={
          Rectangle(lineColor={255,204,51}, lineThickness=0.5, extent={{-20,-2},{20,2}})}));
    end GainOutputs;

    connector HeatFlowInput "Heat flow rate of an ideal system: input of building_mpc"
      RealInput Q_flow(unit="W") "Heat flow rate, positive for heating";
      annotation (Icon(coordinateSystem(preserveAspectRatio=true, extent={{-100,-100},{100,100}}), graphics={
          Polygon(lineColor={0,0,127}, fillColor={0,0,127}, fillPattern=FillPattern.Solid,
            points={{-100,100},{100,0},{-100,-100}})}));
    end HeatFlowInput;
  end Interfaces;

  package Data "Records of constructions and glazings, written by trano from the YAML file"
    record Construction "Opaque construction: layers from the outside (side a) to the inside (side b)"
      parameter Integer nLay "Number of layers";
      parameter Real x[nLay](each unit="m") "Thickness";
      parameter Real k[nLay](each unit="W/(m.K)") "Thermal conductivity";
      parameter Real c[nLay](each unit="J/(kg.K)") "Specific heat capacity";
      parameter Real d[nLay](each unit="kg/m3") "Density";
      parameter Real absIR_a = 0.84 "Long-wave emissivity of side a (outside)";
      parameter Real absIR_b = 0.84 "Long-wave emissivity of side b (inside)";
      parameter Real absSol_a = 0.84 "Solar absorptance of side a (outside)";
      parameter Real absSol_b = 0.84 "Solar absorptance of side b (inside)";
    end Construction;

    record Glazing "Glazing: panes from the outside, angular optics at the incidence angles 0, 10, ..., 90 degrees"
      parameter Integer nPan "Number of panes";
      parameter Real x[nPan](each unit="m") "Thickness of the panes";
      parameter Real d[nPan](each unit="kg/m3") "Density of the panes";
      parameter Real c[nPan](each unit="J/(kg.K)") "Specific heat capacity of the panes";
      parameter Real RPan[nPan](each unit="m2.K/W") "Thermal resistance of each pane";
      parameter Real RGap[nPan - 1](each unit="m2.K/W") "Thermal resistance of each gas gap (EN 673)";
      parameter Real tau[11] "Solar transmittance at the 10 incidence angles, then hemispherical";
      parameter Real absPan[nPan, 11] "Solar absorptance of each pane at the 10 incidence angles, then hemispherical";
      parameter Real absIR_a "Long-wave emissivity of the outer pane, outside face";
      parameter Real absIR_b "Long-wave emissivity of the inner pane, room face";
      parameter Real UFra(unit="W/(m2.K)") = 1.4 "Thermal transmittance of the frame";
    end Glazing;
  end Data;

  package BoundaryConditions "Weather and solar irradiance (after Buildings.BoundaryConditions)"
    model Weather "Weather data, solar position and Perez coefficients for the site"
      parameter Real lat(unit="rad") = 0.8868 "Latitude (Uccle by default)";
      parameter Real lon(unit="rad") = 0.0760 "Longitude (Uccle by default)";
      parameter Real timZon(unit="s") = 3600 "Time zone (offset of the standard time from UTC)";
      parameter Real alt(unit="m") = 100 "Altitude of the site";
      Interfaces.RealInput TDryBul(unit="K") "Outdoor dry-bulb air temperature"
        annotation (Placement(transformation(extent={{-120,60},{-100,80}})));
      Interfaces.RealInput TBlaSky(unit="K") "Black-body sky temperature"
        annotation (Placement(transformation(extent={{-120,40},{-100,60}})));
      Interfaces.RealInput winSpe(unit="m/s") "Wind speed"
        annotation (Placement(transformation(extent={{-120,20},{-100,40}})));
      Interfaces.RealInput winDir(unit="rad") "Wind direction, 0 from the north"
        annotation (Placement(transformation(extent={{-120,0},{-100,20}})));
      Interfaces.RealInput HDirNor(unit="W/m2") "Direct normal irradiance"
        annotation (Placement(transformation(extent={{-120,-20},{-100,0}})));
      Interfaces.RealInput HDifHor(unit="W/m2") "Diffuse horizontal irradiance"
        annotation (Placement(transformation(extent={{-120,-40},{-100,-20}})));
      Interfaces.RealInput HGloHor(unit="W/m2") "Global horizontal irradiance"
        annotation (Placement(transformation(extent={{-120,-60},{-100,-40}})));
      Interfaces.WeatherBus weaBus "Weather data and solar position"
        annotation (Placement(transformation(extent={{90,-10},{110,10}})));
    protected
      Real Bt "Intermediate variable of the equation of time";
      Real eqnTim(unit="s") "Equation of time";
      Real solTim(unit="s") "Solar time";
      Real zen(unit="rad") "Solar zenith angle";
      Real zenLim(unit="rad") "Zenith angle bounded by 90 degrees";
      Real relAirMas "Relative air mass";
      Real skyBri "Sky brightness";
      Real HDifHorBou(unit="W/m2") "Diffuse horizontal irradiance bounded away from 0";
      Real tmp "Intermediate variable of the sky clearness";
      Real skyCle "Sky clearness";
      Real a[8] "Weights of the sky clearness bins";
      Real b[8] "Smooth steps of the sky clearness bins";
      constant Real edges[7] = {1.065, 1.23, 1.50, 1.95, 2.80, 4.50, 6.20} "Sky clearness bin edges";
      constant Real F11[8] = {-0.0083117, 0.1299457, 0.3296958, 0.5682053, 0.8730280, 1.1326077, 1.0601591, 0.6777470};
      constant Real F12[8] = {0.5877285, 0.6825954, 0.4868735, 0.1874525, -0.3920403, -1.2367284, -1.5999137, -0.3272588};
      constant Real F13[8] = {-0.0620636, -0.1513725, -0.2210958, -0.2951290, -0.3616149, -0.4118494, -0.3589221, -0.2504286};
      constant Real F21[8] = {-0.0596012, -0.0189325, 0.0554140, 0.1088631, 0.2255647, 0.2877813, 0.2642124, 0.1561313};
      constant Real F22[8] = {0.0721249, 0.0659650, -0.0639588, -0.1519229, -0.4620442, -0.8230357, -1.1272340, -1.3765031};
      constant Real F23[8] = {-0.0220216, -0.0288748, -0.0260542, -0.0139754, 0.0012448, 0.0558651, 0.1310694, 0.2506212};
    equation
      // Weather data
      weaBus.TDryBul = TDryBul;
      weaBus.TBlaSky = TBlaSky;
      weaBus.winSpe = winSpe;
      weaBus.winDir = winDir;
      weaBus.HDirNor = HDirNor;
      weaBus.HDifHor = HDifHor;
      weaBus.HGloHor = HGloHor;
      weaBus.lat = lat;
      // Solar position (Buildings.BoundaryConditions.SolarGeometry; the model time is the clock time of the year)
      weaBus.decAng = asin(-sin(23.45*pi/180)*cos((time/86400 + 10)*2*pi/365.25));
      Bt = pi*((time + 86400)/86400 - 81)/182;
      eqnTim = 60*(9.87*sin(2*Bt) - 7.53*cos(Bt) - 1.5*sin(Bt));
      solTim = time - timZon + lon*43200/pi + eqnTim;
      weaBus.solHouAng = (solTim/3600 - 12)*2*pi/24;
      weaBus.cosZen = cos(lat)*cos(weaBus.decAng)*cos(weaBus.solHouAng) + sin(lat)*sin(weaBus.decAng);
      zen = acos(Utilities.smoothLimit(weaBus.cosZen, -1, 1, 1e-6));
      // Perez sky model (Buildings.BoundaryConditions.SolarIrradiation.BaseClasses)
      zenLim = Utilities.smoothMin(zen, pi/2, 0.01);
      relAirMas = exp(-0.0001184*alt)/(cos(zenLim) + 0.15*(93.9 - zenLim*180/pi)^(-1.253));
      skyBri = Utilities.smoothMin(HDifHor*relAirMas/(1366.1*(1 + 0.033*cos(2*pi*(solTim/86400 + 1)/365))), 1, 0.025);
      HDifHorBou = Utilities.smoothMax(HDifHor, 0.5e-4, 0.25e-4);
      tmp = 5.534e-6*(180/pi)^3*zen^3;
      skyCle = Utilities.smoothLimit(((HDirNor + HDifHorBou)/HDifHorBou + tmp)/(1 + tmp), 1, 8, 0.01);
      for i in 1:7 loop
        b[i] = Utilities.regStep(edges[i] - skyCle, 1, 0, 0.01);
      end for;
      b[8] = Utilities.regStep(skyCle - edges[7], 1, 0, 0.01);
      a[1] = b[1];
      for i in 2:7 loop
        a[i] = b[i] - b[i - 1];
      end for;
      a[8] = b[8];
      weaBus.F1 = Utilities.smoothMax(0, sum(a[i]*(F11[i] + F12[i]*skyBri + F13[i]*zen) for i in 1:8), 0.01);
      weaBus.F2 = sum(a[i]*(F21[i] + F22[i]*skyBri + F23[i]*zen) for i in 1:8);
      annotation (Icon(coordinateSystem(preserveAspectRatio=false, extent={{-100,-100},{100,100}}), graphics={
          Rectangle(extent={{-100,100},{100,-100}}, lineColor={124,142,255}, fillColor={124,142,255},
            fillPattern=FillPattern.Solid),
          Ellipse(extent={{-73,77},{14,-10}}, lineColor={255,220,220}, lineThickness=1,
            fillPattern=FillPattern.Sphere, fillColor={255,255,0}),
          Polygon(points={{47,53}, {39,21}, {55,26}, {69,25}, {82,19}, {91,-14}, {69,-51}, {5,-55}, {-70,-53},
            {-83,-15}, {-75,12}, {-51,13}, {-39,4}, {-46,35}, {-29,60}, {17,70}, {47,53}}, lineColor={220,220,220},
            lineThickness=0.1, fillPattern=FillPattern.Sphere, smooth=Smooth.Bezier, fillColor={230,230,230}),
          Text(extent={{-98,78},{-60,62}}, textColor={0,0,0}, textString="TDryBul"),
          Text(extent={{-98,58},{-60,42}}, textColor={0,0,0}, textString="TBlaSky"),
          Text(extent={{-98,38},{-60,22}}, textColor={0,0,0}, textString="winSpe"),
          Text(extent={{-98,18},{-60,2}}, textColor={0,0,0}, textString="winDir"),
          Text(extent={{-98,-2},{-60,-18}}, textColor={0,0,0}, textString="HDirNor"),
          Text(extent={{-98,-22},{-60,-38}}, textColor={0,0,0}, textString="HDifHor"),
          Text(extent={{-98,-42},{-60,-58}}, textColor={0,0,0}, textString="HGloHor"),
          Text(extent={{-150,140},{150,100}}, textColor={0,0,255}, textString="%name")}));
    end Weather;

    model TiltedSurface "Solar irradiance on a tilted surface: direct, Perez diffuse (sky and ground), incidence"
      parameter Real azi(unit="rad") "Surface azimuth: 0 south, pi/2 west";
      parameter Real til(unit="rad") "Surface tilt: 0 roof, pi/2 wall";
      parameter Real rho = 0.2 "Ground reflectance";
      Interfaces.WeatherBusIn weaBus
        annotation (Placement(transformation(extent={{-110,-10},{-90,10}})));
      Real cosInc "Cosine of the incidence angle";
      Real HDir(unit="W/m2") "Direct irradiance on the surface";
      Real HDif(unit="W/m2") "Diffuse irradiance on the surface (sky and ground)";
    protected
      constant Real bMin = cos(85*pi/180);
    equation
      cosInc = cos(til)*(cos(weaBus.decAng)*cos(weaBus.solHouAng)*cos(weaBus.lat) + sin(weaBus.decAng)*sin(weaBus.lat))
        + sin(til)*(sin(azi)*cos(weaBus.decAng)*sin(weaBus.solHouAng) + cos(azi)*(cos(weaBus.decAng)
        *cos(weaBus.solHouAng)*sin(weaBus.lat) - sin(weaBus.decAng)*cos(weaBus.lat)));
      HDir = Utilities.positivePart(cosInc*weaBus.HDirNor, 1e-2);
      HDif = weaBus.HDifHor*(0.5*(1 - weaBus.F1)*(1 + cos(til)) + weaBus.F1*Utilities.smoothMax(0, cosInc, 0.01)
        /Utilities.smoothMax(bMin, weaBus.cosZen, 0.01) + weaBus.F2*sin(til)) + weaBus.HGloHor*0.5*rho*(1 - cos(til));
      annotation (Icon(coordinateSystem(preserveAspectRatio=false, extent={{-100,-100},{100,100}}), graphics={
          Rectangle(extent={{-100,100},{100,-100}}, lineColor={0,0,0}, fillColor={255,255,255},
            fillPattern=FillPattern.Solid),
          Ellipse(extent={{-80,80},{-20,20}}, lineColor={255,220,220}, fillColor={255,255,0},
            fillPattern=FillPattern.Sphere),
          Polygon(points={{-20,-80},{80,20},{80,-80},{-20,-80}}, lineColor={0,0,0}, fillColor={175,175,175},
            fillPattern=FillPattern.Solid),
          Line(points={{-30,30},{30,-30}}, color={255,128,0}, arrow={Arrow.None,Arrow.Filled}),
          Text(extent={{-150,150},{150,110}}, textColor={0,0,255}, textString="%name")}));
    end TiltedSurface;
  end BoundaryConditions;

  package Envelope "Walls, floors, roofs and windows (after Buildings.ThermalZones.Detailed and Buildings.HeatTransfer)"
    partial model PartialSurface "A surface of a zone: area, orientation and its bus"
      parameter Real A(unit="m2") "Area seen from the room";
      parameter Real azi(unit="rad") = 0 "Azimuth: 0 south, pi/2 west";
      parameter Real til(unit="rad") "Tilt: 0 roof (ceiling), pi/2 wall, pi floor";
      parameter Real T_start(unit="K") = 294.15 "Initial temperature";
      Interfaces.SurfaceBus propsBus_a "Connection to the zone"
        annotation (Placement(transformation(extent={{90,-10},{110,10}})));
    protected
      parameter Real cIntPos = Utilities.convectionCoefficient(til, true) "Interior natural convection, surface warmer";
      parameter Real cIntNeg = Utilities.convectionCoefficient(til, false) "Interior natural convection, surface colder";
      parameter Real isFloor = if abs(sin(til)) < 1e-6 and cos(til) < 0 then 1 else 0;
    end PartialSurface;

    partial model PartialOpaque "Conduction through the layers of a construction, one node at each layer boundary"
      extends PartialSurface;
      parameter Data.Construction constructionType "Construction, layers from the outside";
      parameter Boolean stateAtSurface_a = true "Capacity at the outer surface (false: it is held at a temperature)";
    protected
      parameter Integer nLay = constructionType.nLay;
      parameter Real C[nLay + 1](each unit="J/K") = {A*((if i > 1 then constructionType.x[i - 1]*constructionType.d[i - 1]
        *constructionType.c[i - 1]/2 else 0) + (if i <= nLay then constructionType.x[i]*constructionType.d[i]
        *constructionType.c[i]/2 else 0)) for i in 1:nLay + 1} "Capacity of each node";
      parameter Real G[nLay](each unit="W/K") = {A*constructionType.k[i]/constructionType.x[i] for i in 1:nLay}
        "Conductance of each layer";
      annotation (Icon(coordinateSystem(preserveAspectRatio=false, extent={{-100,-100},{100,100}}), graphics={
          Rectangle(extent={{0,80},{80,-80}}, fillColor={175,175,175}, fillPattern=FillPattern.Solid,
            lineColor={175,175,175}),
          Rectangle(extent={{-80,80},{0,-80}}, fillColor={215,215,215}, fillPattern=FillPattern.Solid,
            lineColor={175,175,175}),
          Line(points={{-92,0},{90,0}}, color={0,0,0}, thickness=0.5),
          Line(points={{-18,-40},{-32,-40}}, color={0,0,0}, thickness=0.5),
          Line(points={{-12,-32},{-38,-32}}, color={0,0,0}, thickness=0.5),
          Line(points={{-25,0},{-25,-32}}, color={0,0,0}, thickness=0.5),
          Line(points={{32,-40},{18,-40}}, color={0,0,0}, thickness=0.5),
          Line(points={{38,-32},{12,-32}}, color={0,0,0}, thickness=0.5),
          Line(points={{25,0},{25,-32}}, color={0,0,0}, thickness=0.5),
          Rectangle(extent={{-60,6},{-40,-6}}, lineColor={0,0,0}, lineThickness=0.5, fillColor={255,255,255},
            fillPattern=FillPattern.Solid),
          Rectangle(extent={{-10,6},{10,-6}}, lineColor={0,0,0}, lineThickness=0.5, fillColor={255,255,255},
            fillPattern=FillPattern.Solid),
          Rectangle(extent={{40,6},{60,-6}}, lineColor={0,0,0}, lineThickness=0.5, fillColor={255,255,255},
            fillPattern=FillPattern.Solid),
          Text(extent={{-150,150},{150,110}}, textColor={0,0,255}, textString="%name")}));
    end PartialOpaque;

    model OuterWall "Exterior wall or roof: wind and sky at the outside, sun, conduction, room exchanges"
      extends PartialOpaque;
      Real T[nLay + 1](each unit="K", each start=T_start, each fixed=true) "Node temperatures, outside first";
      BoundaryConditions.TiltedSurface sol(final azi=azi, final til=til) "Irradiance on the outer surface"
        annotation (Placement(transformation(extent={{-70,60},{-50,80}})));
      Real QSol(unit="W") "Absorbed solar radiation";
      Real QExt(unit="W") "Heat from the outer surface to the outside air and the sky";
      Real QInt(unit="W") "Heat from the inner surface to the room air";
    protected
      parameter Real cExtPos = Utilities.convectionCoefficient(pi - til, true) "Outer face: tilt pi - til";
      parameter Real cExtNeg = Utilities.convectionCoefficient(pi - til, false);
    equation
      connect(propsBus_a.wea, sol.weaBus);
      QSol = constructionType.absSol_a*A*(sol.HDir + sol.HDif);
      QExt = Functions.exteriorExchange(T[1], A, til, azi, cExtPos, cExtNeg, constructionType.absIR_a, propsBus_a.hConExt,
        propsBus_a.wea.TDryBul, propsBus_a.wea.TBlaSky, propsBus_a.wea.winSpe, propsBus_a.wea.winDir);
      QInt = Functions.interiorConvection(T[nLay + 1] - propsBus_a.con.T, A, cIntPos, cIntNeg, propsBus_a.hConInt);
      C[1]*der(T[1]) = QSol - QExt - G[1]*(T[1] - T[2]);
      for i in 2:nLay loop
        der(T[i]) = (G[i - 1]*(T[i - 1] - T[i]) - G[i]*(T[i] - T[i + 1]))/C[i];
      end for;
      C[nLay + 1]*der(T[nLay + 1]) = G[nLay]*(T[nLay] - T[nLay + 1]) - QInt + propsBus_a.rad.Q_flow;
      propsBus_a.con.Q_flow = -QInt;
      propsBus_a.rad.T = T[nLay + 1];
      propsBus_a.A = A;
      propsBus_a.epsLw = constructionType.absIR_b;
      propsBus_a.absSol = constructionType.absSol_b;
      propsBus_a.tauSol = 0;
      propsBus_a.isFloor = isFloor;
      propsBus_a.QTraDir = 0;
      propsBus_a.QTraDif = 0;
      annotation (Icon(coordinateSystem(preserveAspectRatio=false, extent={{-100,-100},{100,100}}), graphics={
          Ellipse(extent={{-100,100},{-68,68}}, lineColor={255,255,0}, fillColor={255,213,170},
            fillPattern=FillPattern.Sphere)}));
    end OuterWall;

    model BoundaryWall "Floor on ground or over outdoor air: the outer surface is held at a temperature"
      extends PartialOpaque(final stateAtSurface_a=false);
      parameter Boolean outdoorAir = false "true: the outer surface at the outdoor air temperature";
      parameter Real TGro(unit="K") = 283.15 "Ground temperature";
      Real T[nLay](each unit="K", each start=T_start, each fixed=true) "Node temperatures, the outer surface excluded";
      Real QInt(unit="W") "Heat from the inner surface to the room air";
    protected
      Real TNod[nLay + 1](each unit="K") "Node temperatures, the outer surface first";
    equation
      TNod[1] = if outdoorAir then propsBus_a.wea.TDryBul else TGro;
      for i in 1:nLay loop
        TNod[i + 1] = T[i];
      end for;
      QInt = Functions.interiorConvection(T[nLay] - propsBus_a.con.T, A, cIntPos, cIntNeg, propsBus_a.hConInt);
      for i in 1:nLay - 1 loop
        der(T[i]) = (G[i]*(TNod[i] - T[i]) - G[i + 1]*(T[i] - T[i + 1]))/C[i + 1];
      end for;
      C[nLay + 1]*der(T[nLay]) = G[nLay]*(TNod[nLay] - T[nLay]) - QInt + propsBus_a.rad.Q_flow;
      propsBus_a.con.Q_flow = -QInt;
      propsBus_a.rad.T = T[nLay];
      propsBus_a.A = A;
      propsBus_a.epsLw = constructionType.absIR_b;
      propsBus_a.absSol = constructionType.absSol_b;
      propsBus_a.tauSol = 0;
      propsBus_a.isFloor = isFloor;
      propsBus_a.QTraDir = 0;
      propsBus_a.QTraDif = 0;
      annotation (Icon(coordinateSystem(preserveAspectRatio=false, extent={{-100,-100},{100,100}}), graphics={
          Rectangle(extent={{-100,-80},{-80,-100}}, lineColor={127,0,0}, fillColor={127,0,0},
            fillPattern=FillPattern.Backward)}));
    end BoundaryWall;

    model AdiabaticWall "Wall without heat flow through its outer surface"
      extends PartialOpaque;
      Real T[nLay + 1](each unit="K", each start=T_start, each fixed=true) "Node temperatures, outside first";
      Real QInt(unit="W") "Heat from the inner surface to the room air";
    equation
      QInt = Functions.interiorConvection(T[nLay + 1] - propsBus_a.con.T, A, cIntPos, cIntNeg, propsBus_a.hConInt);
      C[1]*der(T[1]) = -G[1]*(T[1] - T[2]);
      for i in 2:nLay loop
        der(T[i]) = (G[i - 1]*(T[i - 1] - T[i]) - G[i]*(T[i] - T[i + 1]))/C[i];
      end for;
      C[nLay + 1]*der(T[nLay + 1]) = G[nLay]*(T[nLay] - T[nLay + 1]) - QInt + propsBus_a.rad.Q_flow;
      propsBus_a.con.Q_flow = -QInt;
      propsBus_a.rad.T = T[nLay + 1];
      propsBus_a.A = A;
      propsBus_a.epsLw = constructionType.absIR_b;
      propsBus_a.absSol = constructionType.absSol_b;
      propsBus_a.tauSol = 0;
      propsBus_a.isFloor = isFloor;
      propsBus_a.QTraDir = 0;
      propsBus_a.QTraDif = 0;
      annotation (Icon(coordinateSystem(preserveAspectRatio=false, extent={{-100,-100},{100,100}}), graphics={
          Line(points={{-90,80},{-90,-80}}, color={0,0,0}, thickness=1)}));
    end AdiabaticWall;

    model InternalWall "Wall or floor between two zones: side a faces the zone of propsBus_a, side b the other"
      extends PartialOpaque;
      parameter Real epsLw = 0.84 "Long-wave emissivity of both faces (Buildings surBou)";
      parameter Real absSol = 0.84 "Solar absorptance of both faces (Buildings surBou)";
      Interfaces.SurfaceBus propsBus_b "Connection to the zone of side b"
        annotation (Placement(transformation(extent={{-110,-10},{-90,10}})));
      Real T[nLay + 1](each unit="K", each start=T_start, each fixed=true) "Node temperatures, side a first";
      Real QInt_a(unit="W") "Heat from side a to the air of its zone";
      Real QInt_b(unit="W") "Heat from side b to the air of its zone";
    protected
      parameter Real cPos_b = Utilities.convectionCoefficient(pi - til, true) "Side b faces the other way";
      parameter Real cNeg_b = Utilities.convectionCoefficient(pi - til, false);
      parameter Real isFloor_b = if abs(sin(til)) < 1e-6 and cos(til) > 0 then 1 else 0;
    equation
      QInt_a = Functions.interiorConvection(T[1] - propsBus_a.con.T, A, cIntPos, cIntNeg, propsBus_a.hConInt);
      QInt_b = Functions.interiorConvection(T[nLay + 1] - propsBus_b.con.T, A, cPos_b, cNeg_b, propsBus_b.hConInt);
      C[1]*der(T[1]) = -G[1]*(T[1] - T[2]) - QInt_a + propsBus_a.rad.Q_flow;
      for i in 2:nLay loop
        der(T[i]) = (G[i - 1]*(T[i - 1] - T[i]) - G[i]*(T[i] - T[i + 1]))/C[i];
      end for;
      C[nLay + 1]*der(T[nLay + 1]) = G[nLay]*(T[nLay] - T[nLay + 1]) - QInt_b + propsBus_b.rad.Q_flow;
      propsBus_a.con.Q_flow = -QInt_a;
      propsBus_a.rad.T = T[1];
      propsBus_a.A = A;
      propsBus_a.epsLw = epsLw;
      propsBus_a.absSol = absSol;
      propsBus_a.tauSol = 0;
      propsBus_a.isFloor = isFloor;
      propsBus_a.QTraDir = 0;
      propsBus_a.QTraDif = 0;
      propsBus_b.con.Q_flow = -QInt_b;
      propsBus_b.rad.T = T[nLay + 1];
      propsBus_b.A = A;
      propsBus_b.epsLw = epsLw;
      propsBus_b.absSol = absSol;
      propsBus_b.tauSol = 0;
      propsBus_b.isFloor = isFloor_b;
      propsBus_b.QTraDir = 0;
      propsBus_b.QTraDif = 0;
    end InternalWall;

    model Window "Glazing with its frame: panes, gas gaps, optics of the glazing (Buildings), sky and wind outside"
      extends PartialSurface;
      parameter Data.Glazing glazing "Glazing, panes from the outside";
      parameter Real frac = 0 "Frame share of the window area";
      parameter Real hFraExt(unit="W/(m2.K)") = 25 "Exterior film coefficient of the frame";
      parameter Real hFraInt(unit="W/(m2.K)") = 7.7 "Interior film coefficient of the frame";
      parameter Real cGla(unit="J/(kg.K)") = 720 "Specific heat capacity of glass when the glazing gives none";
      Real T[glazing.nPan](each unit="K", each start=T_start, each fixed=true) "Pane temperatures, outside first";
      BoundaryConditions.TiltedSurface sol(final azi=azi, final til=til) "Irradiance on the window"
        annotation (Placement(transformation(extent={{-70,60},{-50,80}})));
      Real QExt(unit="W") "Heat from the outer pane to the outside air and the sky";
      Real QInt(unit="W") "Heat from the inner pane to the room air";
      Real QFra(unit="W") "Heat through the frame, from the room air to the outside";
      Real cosInc "Cosine of incidence, 0 when the sun is behind the window";
    protected
      constant Real cosAng[10] = {cos(i*pi/18) for i in 0:9} "Cosine of the tabulated incidence angles";
      parameter Integer nPan = glazing.nPan;
      parameter Real AGla(unit="m2") = A*(1 - frac) "Glass area";
      parameter Real CPan[nPan](each unit="J/K") = {AGla*glazing.x[i]*glazing.d[i]*(if glazing.c[i] > 0 then glazing.c[i]
        else cGla) for i in 1:nPan} "Capacity of each pane";
      parameter Real GGap[nPan - 1](each unit="W/K") = {AGla/(glazing.RPan[i]/2 + glazing.RGap[i] + glazing.RPan[i + 1]/2)
        for i in 1:nPan - 1} "Conductance between two panes";
      parameter Real tauCoe[5] = Utilities.polynomialFit(cosAng, glazing.tau[1:10])
        "Direct transmittance in cos(inc)";
      parameter Real absCoe[nPan, 5] = {Utilities.polynomialFit(cosAng, glazing.absPan[i, 1:10]) for i in 1:nPan}
        "Direct absorptance of each pane in cos(inc)";
      parameter Real GFra(unit="W/K") = A*frac/(1/hFraExt + 1/glazing.UFra + 1/hFraInt) "Frame conductance";
      parameter Real cExtPos = Utilities.convectionCoefficient(pi - til, true);
      parameter Real cExtNeg = Utilities.convectionCoefficient(pi - til, false);
      Real QAbs[nPan](each unit="W") "Absorbed solar radiation of each pane";
    equation
      connect(propsBus_a.wea, sol.weaBus);
      cosInc = Utilities.positivePart(sol.cosInc, 1e-2);
      for i in 1:nPan loop
        QAbs[i] = AGla*(sol.HDir*Utilities.polynomial(absCoe[i, :], cosInc) + sol.HDif*glazing.absPan[i, 11]);
      end for;
      QExt = AGla*(4 + 4*sqrt(propsBus_a.wea.winSpe^2 + 0.01))*(T[1] - propsBus_a.wea.TDryBul)
        + Functions.skyExchange(T[1], AGla, til, glazing.absIR_a, propsBus_a.wea.TDryBul, propsBus_a.wea.TBlaSky);
      QInt = Functions.interiorConvection(T[nPan] - propsBus_a.con.T, AGla, cIntPos, cIntNeg, propsBus_a.hConInt);
      QFra = GFra*(propsBus_a.con.T - propsBus_a.wea.TDryBul);
      if nPan == 1 then
        CPan[1]*der(T[1]) = QAbs[1] - QExt - QInt + propsBus_a.rad.Q_flow;
      else
        CPan[1]*der(T[1]) = QAbs[1] - QExt - GGap[1]*(T[1] - T[2]);
        for i in 2:nPan - 1 loop
          der(T[i]) = (QAbs[i] + GGap[i - 1]*(T[i - 1] - T[i]) - GGap[i]*(T[i] - T[i + 1]))/CPan[i];
        end for;
        CPan[nPan]*der(T[nPan]) = QAbs[nPan] + GGap[nPan - 1]*(T[nPan - 1] - T[nPan]) - QInt + propsBus_a.rad.Q_flow;
      end if;
      // the room air loses the heat that leaves through the frame and takes the heat of the inner pane
      propsBus_a.con.Q_flow = QFra - QInt;
      propsBus_a.rad.T = T[nPan];
      propsBus_a.A = AGla;
      propsBus_a.epsLw = glazing.absIR_b;
      propsBus_a.absSol = glazing.absPan[nPan, 11];
      propsBus_a.tauSol = glazing.tau[11];
      propsBus_a.isFloor = 0;
      propsBus_a.QTraDir = AGla*sol.HDir*Utilities.polynomial(tauCoe, cosInc);
      propsBus_a.QTraDif = AGla*sol.HDif*glazing.tau[11];
      annotation (Icon(coordinateSystem(preserveAspectRatio=false, extent={{-100,-100},{100,100}}), graphics={
          Line(points={{-37,-44},{14,-44}}, color={0,0,0}),
          Polygon(points={{14,80},{14,-44},{45,-76},{45,48},{14,80}}, lineColor={0,0,0}, fillColor={215,215,215},
            fillPattern=FillPattern.Solid),
          Polygon(points={{19,69},{19,-42},{39,-62},{39,48},{19,69}}, lineColor={0,0,0}, fillColor={170,213,255},
            fillPattern=FillPattern.Solid),
          Line(points={{-51,80},{24,80}}, color={0,0,0}),
          Line(points={{-6,-76},{45,-76}}, color={0,0,0}),
          Polygon(points={{-10,80},{-10,-44},{21,-76},{21,48},{-10,80}}, lineColor={0,0,0},
            fillColor={215,215,215}, fillPattern=FillPattern.Solid),
          Polygon(points={{-5,69},{-5,-42},{15,-62},{15,48},{-5,69}}, lineColor={0,0,0}, fillColor={170,213,255},
            fillPattern=FillPattern.Solid),
          Polygon(points={{-37,80},{-37,-44},{-6,-76},{-6,48},{-37,80}}, lineColor={0,0,0},
            fillColor={215,215,215}, fillPattern=FillPattern.Solid),
          Polygon(points={{-32,68},{-32,-43},{-12,-63},{-12,47},{-32,68}}, lineColor={0,0,0},
            fillColor={170,213,255}, fillPattern=FillPattern.Solid),
          Line(points={{-17,48},{58,48}}, color={0,0,0}),
          Ellipse(extent={{-113,117},{-82,85}}, lineColor={255,255,0}, fillColor={255,213,170},
            fillPattern=FillPattern.Sphere),
          Text(extent={{-150,150},{150,110}}, textColor={0,0,255}, textString="%name")}));
    end Window;

    package Functions "Surface heat transfer"
      function interiorConvection "Heat from a room surface to the air: natural convection, or a fixed coefficient"
        input Real dT(unit="K") "Surface minus air temperature";
        input Real A(unit="m2");
        input Real cPos;
        input Real cNeg;
        input Real hFix(unit="W/(m2.K)") "Fixed coefficient, 0 for the natural convection law";
        output Real Q_flow(unit="W");
      algorithm
        Q_flow := if hFix > 0 then hFix*A*dT else Utilities.naturalConvection(dT, A, cPos, cNeg);
      end interiorConvection;

      function skyExchange "Long-wave exchange with sky and ground (Buildings SkyRadiationExchange)"
        input Real T(unit="K") "Surface temperature";
        input Real A(unit="m2");
        input Real til(unit="rad");
        input Real eps "Long-wave emissivity";
        input Real TOut(unit="K");
        input Real TBlaSky(unit="K");
        output Real Q_flow(unit="W") "Heat from the surface";
      protected
        Real vieFacSky = (pi - til)/pi;
        Real TEnv;
      algorithm
        TEnv := (vieFacSky*TBlaSky^4 + (1 - vieFacSky)*TOut^4)^0.25;
        Q_flow := 4*sigma*eps*A*TEnv^3*(T - TEnv);
      end skyExchange;

      function exteriorExchange
        "Heat from an outer surface to the outside: natural and wind-driven convection (Buildings TemperatureWind)
         or a fixed coefficient, and long-wave exchange with sky and ground"
        input Real T(unit="K") "Surface temperature";
        input Real A(unit="m2");
        input Real til(unit="rad");
        input Real azi(unit="rad");
        input Real cPos;
        input Real cNeg;
        input Real eps "Long-wave emissivity";
        input Real hFix(unit="W/(m2.K)") "Fixed convection coefficient, 0 for the wind-dependent law";
        input Real TOut(unit="K");
        input Real TBlaSky(unit="K");
        input Real v(unit="m/s") "Wind speed";
        input Real dir(unit="rad") "Wind direction, 0 from the north";
        input Real R = 1.67 "Surface roughness factor (rough)";
        output Real Q_flow(unit="W");
      protected
        Real W "Wind direction modifier: 1 windward, 0.5 leeward, 0.75 without wind";
        Real hF(unit="W/(m2.K)") "Forced convection coefficient";
      algorithm
        W := 0.75 + (0.5*(0.5 + 0.5*(cos(azi + pi - dir) - cos(1.7453292519943295))
          /sqrt((cos(azi + pi - dir) - cos(1.7453292519943295))^2 + 0.0025)) - 0.25)
          *(0.5 + 0.5*(v - 0.25)/sqrt((v - 0.25)^2 + 0.015625));
        hF := 2.537*W*R*2/A^0.25*(v^2 + 0.0625)^0.25;
        Q_flow := (if hFix > 0 then hFix*A*(T - TOut) else Utilities.naturalConvection(T - TOut, A, cPos, cNeg)
          + A*hF*(T - TOut)) + skyExchange(T, A, til, eps, TOut, TBlaSky);
      end exteriorExchange;
    end Functions;
  end Envelope;

  package Zones "Thermal zones"
    partial model PartialZone
      "Room air, long-wave exchange between its surfaces, distribution of the transmitted solar radiation"
      parameter Integer nSurf(min=1) "Number of surfaces";
      parameter Real AFlo(unit="m2") "Floor area";
      parameter Real hRoo(unit="m") "Height";
      parameter Real V(unit="m3") = AFlo*hRoo "Air volume";
      parameter Real ACH(unit="1/h") = 0 "Air changes per hour by infiltration of outdoor air";
      parameter Real mSenFac = 1 "Factor for the sensible heat capacity of the air";
      parameter Real T_start(unit="K") = 294.15 "Initial temperature";
      parameter Real hConInt(unit="W/(m2.K)") = 0 "Fixed interior convection coefficient, 0 for the natural law";
      parameter Real hConExt(unit="W/(m2.K)") = 0 "Fixed exterior convection coefficient, 0 for the wind law";
      parameter Real T0Rad(unit="K") = 293.15 "Linearization temperature of the long-wave exchange";
      Interfaces.WeatherBusIn weaBus "Weather"
        annotation (Placement(transformation(extent={{-90,90},{-70,110}})));
      Interfaces.ZoneSurfaceBus propsBus[nSurf] "Surfaces"
        annotation (Placement(transformation(extent={{90,-20},{110,20}})));
      Interfaces.HeatPort heaPorAir "Convective heat (emitters)"
        annotation (Placement(transformation(extent={{-110,-10},{-90,10}})));
      Interfaces.HeatPort heaPorRad "Radiant heat (emitters), at the mean surface temperature"
        annotation (Placement(transformation(extent={{-110,-50},{-90,-30}})));
      Interfaces.Gains qGai_flow "Internal gains"
        annotation (Placement(transformation(extent={{-120,30},{-100,50}})));
      Real TAir(unit="K", start=T_start, fixed=true) "Zone air temperature";
      Real TRad(unit="K") "Radiant star temperature";
      Real QVen(unit="W") "Heat brought by the ventilation";
    protected
      Real G[nSurf](each unit="W/K") "Long-wave conductance of each surface to the star";
      Real QDir(unit="W") "Transmitted direct solar radiation";
      Real QDif(unit="W") "Transmitted diffuse solar radiation";
      Real AFloSur(unit="m2") "Area of the floors";
      Real epsTauA(unit="m2") "Absorbing and transmitting area";
      Real kDif[nSurf] "Share of the diffuse radiation absorbed by each surface";
      Real kDir[nSurf] "Share of the direct radiation absorbed by each surface (floors first)";
    equation
      for i in 1:nSurf loop
        connect(weaBus, propsBus[i].wea);
        propsBus[i].hConInt = hConInt;
        propsBus[i].hConExt = hConExt;
        G[i] = 4*sigma*T0Rad^3*propsBus[i].epsLw*propsBus[i].A;
        propsBus[i].con.T = TAir;
      end for;
      // Long-wave exchange through a radiant star: the exact equivalent of Buildings' linearized radiosity exchange
      // with view factors A_j/sum(A); radiant gains reach the surfaces in proportion to epsilon_i*A_i
      TRad = (sum(G[i]*propsBus[i].rad.T for i in 1:nSurf) + heaPorRad.Q_flow + AFlo*qGai_flow.QRad)/sum(G);
      heaPorRad.T = sum(G[i]*propsBus[i].rad.T for i in 1:nSurf)/sum(G);
      // Transmitted solar radiation (Buildings SolarRadiationExchange): direct radiation on the floors first
      QDir = sum(propsBus[i].QTraDir for i in 1:nSurf);
      QDif = sum(propsBus[i].QTraDif for i in 1:nSurf);
      AFloSur = sum(propsBus[i].isFloor*propsBus[i].A for i in 1:nSurf);
      epsTauA = sum((propsBus[i].absSol + propsBus[i].tauSol)*propsBus[i].A for i in 1:nSurf);
      for i in 1:nSurf loop
        kDif[i] = propsBus[i].absSol*propsBus[i].A/epsTauA;
        kDir[i] = noEvent(if AFloSur > 0 then (if propsBus[i].isFloor > 0.5 then propsBus[i].absSol*propsBus[i].A
          /AFloSur else sum(propsBus[j].isFloor*propsBus[j].A*(1 - propsBus[j].absSol - propsBus[j].tauSol)
          for j in 1:nSurf)/AFloSur*propsBus[i].absSol*propsBus[i].A/sum((1 - propsBus[j].isFloor)*(propsBus[j].absSol
          + propsBus[j].tauSol)*propsBus[j].A for j in 1:nSurf)) else kDif[i]);
        propsBus[i].rad.Q_flow = -(G[i]*(TRad - propsBus[i].rad.T) + kDir[i]*QDir + kDif[i]*QDif);
      end for;
      // Air
      mSenFac*rhoAir*cpAir*V*der(TAir) = sum(propsBus[i].con.Q_flow for i in 1:nSurf) + heaPorAir.Q_flow + AFlo*qGai_flow.QCon
        + rhoAir*cpAir*V*ACH/3600*(weaBus.TDryBul - TAir) + QVen;
      heaPorAir.T = TAir;
      annotation (Icon(coordinateSystem(preserveAspectRatio=false, extent={{-100,-100},{100,100}}), graphics={
          Rectangle(extent={{-80,-80},{80,80}}, lineColor={95,95,95}, fillColor={95,95,95},
            fillPattern=FillPattern.Solid),
          Rectangle(extent={{-70,70},{70,-70}}, pattern=LinePattern.None, lineColor={117,148,176},
            fillColor={170,213,255}, fillPattern=FillPattern.Sphere),
          Rectangle(extent={{70,35},{80,-35}}, lineColor={95,95,95}, fillColor={255,255,255},
            fillPattern=FillPattern.Solid),
          Rectangle(extent={{73,35},{77,-35}}, lineColor={95,95,95}, fillColor={170,213,255},
            fillPattern=FillPattern.Solid),
          Text(extent={{-30,6},{-11,-5}}, textColor={0,0,0}, textString="air"),
          Text(extent={{-36,-11},{-11,-25}}, textColor={0,0,0}, textString="radiation"),
          Text(extent={{-52,-62},{-27,-76}}, textColor={0,0,0}, textString="surface"),
          Text(extent={{-150,140},{150,100}}, textColor={0,0,255}, textString="%name")}));
    end PartialZone;

    model Zone "Thermal zone"
      extends PartialZone;
    equation
      QVen = 0;
    end Zone;

    model VentilatedZone "Thermal zone with supply and extract air of a ventilation unit"
      extends PartialZone;
      parameter Integer nPorts_a = 1 "Number of supply air connections";
      parameter Integer nPorts_b = 1 "Number of extract air connections";
      Ventilation.AirInlet ports_a[nPorts_a] "Supply air"
        annotation (Placement(transformation(extent={{-50,-110},{-30,-90}})));
      Ventilation.AirOutlet ports_b[nPorts_b] "Extract air, at the zone air temperature"
        annotation (Placement(transformation(extent={{30,-110},{50,-90}})));
    equation
      // the extract ducts carry the flows of the supply ones: the fan speed passes through the zone
      for i in 1:nPorts_b loop
        ports_b[i].T = TAir;
        ports_b[i].y = sum(ports_a[j].y for j in 1:nPorts_a)/nPorts_a;
      end for;
      QVen = sum(ports_a[i].m_flow*cpAir*(ports_a[i].T - TAir) for i in 1:nPorts_a);
    end VentilatedZone;

    model AirTemperatureSensor "Air temperature of a zone, without heat flow (the data bus reads it)"
      Interfaces.HeatPort port "Air of the zone"
        annotation (Placement(transformation(extent={{-110,-10},{-90,10}})));
      Interfaces.RealOutput T(unit="K") "Air temperature"
        annotation (Placement(transformation(extent={{100,-10},{120,10}})));
    equation
      port.Q_flow = 0;
      T = port.T;
      annotation (Icon(coordinateSystem(preserveAspectRatio=false, extent={{-100,-100},{100,100}}), graphics={
          Ellipse(extent={{-20,-80},{20,-40}}, lineColor={0,0,0}, fillColor={191,0,0}, fillPattern=FillPattern.Solid),
          Rectangle(extent={{-12,60},{12,-44}}, lineColor={0,0,0}, fillColor={191,0,0}, fillPattern=FillPattern.Solid),
          Text(extent={{-150,140},{150,100}}, textColor={0,0,255}, textString="%name")}));
    end AirTemperatureSensor;

    model InternalGains "Internal gains of a zone per floor area, from two signals"
      Interfaces.RealInput QCon(unit="W/m2") "Convective internal gains per floor area"
        annotation (Placement(transformation(extent={{-140,20},{-100,60}})));
      Interfaces.RealInput QRad(unit="W/m2") "Radiant internal gains per floor area"
        annotation (Placement(transformation(extent={{-140,-60},{-100,-20}})));
      Interfaces.GainOutputs gai "Internal gains per floor area"
        annotation (Placement(transformation(extent={{100,-10},{120,10}})));
    equation
      gai.QCon = QCon;
      gai.QRad = QRad;
      annotation (Icon(coordinateSystem(preserveAspectRatio=false, extent={{-100,-100},{100,100}}), graphics={
          Rectangle(extent={{-100,100},{100,-100}}, lineColor={0,0,127}, fillColor={255,255,255},
            fillPattern=FillPattern.Solid),
          Text(extent={{-150,140},{150,100}}, textColor={0,0,255}, textString="%name")}));
    end InternalGains;
  end Zones;

  package Hydronics
    "Water circuits after Buildings.Fluid. Two modes, set by the evaluated parameter pressureDriven of every component:
     set flows (each valve sets the flow of its branch, the production closes the balance: the model of optimal
     control), or pressure-driven flows (closed-loop simulation: a pressure node at the inlet of every component, the
     flow of every outlet from its conductance, the pumps on their curves, as the linearized circuits of Buildings)"
    partial model PartialFlow
      "Water ports as arrays, one element per connection: the inlets mix, every outlet leaves at TOut; with
       pressure-driven flows, the inlets meet in a pressure node of small compliance"
      parameter Integer nPorts_a = 1 "Number of connections of the inlet";
      parameter Integer nPorts_b = 1 "Number of connections of the outlet";
      parameter Real m_flow_small(unit="kg/s") = 1e-6 "Flow below which the inlet takes the mean inlet temperature";
      parameter Boolean pressureDriven = false
        "true: flows from the pressures of the circuit (closed loop); false: flows set by the valves (optimal control)"
        annotation (Evaluate=true);
      parameter Real tauHyd(unit="s") = 5 "Time constant of the pressure of the inlet node (pressure-driven flows)";
      parameter Real GHyd(unit="kg/(s.Pa)") = 1e-4 "Conductance scaling the compliance of the inlet node";
      Interfaces.WaterInlet port_a[nPorts_a] "Inlet"
        annotation (Placement(transformation(extent={{-110,-10},{-90,10}})));
      Interfaces.WaterOutlet port_b[nPorts_b] "Outlet"
        annotation (Placement(transformation(extent={{90,-10},{110,10}})));
      Real m_flow(unit="kg/s") "Flow through the component";
      Real TIn(unit="K") "Mixed inlet temperature";
      Real TOut(unit="K") "Outlet temperature";
      Real pIn(unit="Pa", start=0, fixed=pressureDriven) "Pressure of the inlet node";
      Real mTra(unit="kg/s") "Flow carrying the inlet water through (its positive part with pressure-driven flows)";
    equation
      m_flow = sum(port_a[i].m_flow for i in 1:nPorts_a);
      if pressureDriven then
        // flows may reverse while the pressures settle: the inlets mix with the positive part of their flows
        mTra = Utilities.positivePart(m_flow, m_flow_small);
        TIn = (sum(Utilities.positivePart(port_a[i].m_flow, m_flow_small)*port_a[i].T for i in 1:nPorts_a)
          + m_flow_small*sum(port_a[i].T for i in 1:nPorts_a)/nPorts_a)
          /(sum(Utilities.positivePart(port_a[i].m_flow, m_flow_small) for i in 1:nPorts_a) + m_flow_small);
      else
        mTra = m_flow;
        TIn = (sum(port_a[i].m_flow*port_a[i].T for i in 1:nPorts_a) + m_flow_small*sum(port_a[i].T for i in 1:nPorts_a)
          /nPorts_a)/(m_flow + m_flow_small);
      end if;
      for i in 1:nPorts_b loop
        port_b[i].T = TOut;
      end for;
      for i in 1:nPorts_a loop
        port_a[i].p = pIn;
      end for;
      if pressureDriven then
        tauHyd*GHyd*der(pIn) = m_flow + sum(port_b[i].m_flow for i in 1:nPorts_b);
      else
        pIn = 0;
      end if;
    end PartialFlow;

    partial model PartialConserving "Mass is conserved: what enters leaves"
      extends PartialFlow;
    equation
      if not pressureDriven then
        m_flow + sum(port_b[i].m_flow for i in 1:nPorts_b) = 0;
      end if;
    end PartialConserving;

    partial model PartialLink
      "Pressure-driven outlets of a component without resistance in Buildings: a small linear one, dpLink at the
       nominal flow of each outlet"
      extends PartialConserving(final GHyd=nPorts_b*GLink);
      parameter Real m_flow_nominal(unit="kg/s") = 0.15 "Nominal flow";
      parameter Real dpLink(unit="Pa") = 1000 "Pressure drop at the nominal flow (pressure-driven flows)";
      final parameter Real GLink(unit="kg/(s.Pa)") = m_flow_nominal/nPorts_b/dpLink "Conductance of each outlet";
    equation
      if pressureDriven then
        for i in 1:nPorts_b loop
          port_b[i].m_flow = -GLink*(pIn - port_b[i].p);
        end for;
      end if;
    end PartialLink;

    model Pipe "Pass-through (junctions, sensors, pumps without a power model)"
      extends PartialLink;
    equation
      TOut = TIn;
      annotation (Icon(coordinateSystem(preserveAspectRatio=false, extent={{-100,-100},{100,100}}), graphics={
          Rectangle(extent={{-100,40},{100,-40}}, lineColor={0,0,0}, fillPattern=FillPattern.HorizontalCylinder,
            fillColor={192,192,192}),
          Rectangle(extent={{-100,22},{100,-24}}, lineColor={0,0,0}, fillPattern=FillPattern.HorizontalCylinder,
            fillColor={0,127,255}),
          Text(extent={{-150,-110},{150,-150}}, textColor={0,0,255}, textString="%name")}));
    end Pipe;

    model TemperatureSensor "Pass-through: T is the water temperature"
      extends PartialLink;
      Interfaces.RealOutput T(unit="K") "Measured temperature"
        annotation (Placement(transformation(extent={{-10,-10},{10,10}}, rotation=90, origin={0,110})));
    equation
      TOut = TIn;
      T = TIn;
      annotation (Icon(coordinateSystem(preserveAspectRatio=false, extent={{-100,-100},{100,100}}), graphics={
          Line(points={{-100,0},{92,0}}, color={0,128,255}),
          Ellipse(extent={{-20,-58},{20,-20}}, lineColor={0,0,0}, lineThickness=0.5, fillColor={191,0,0},
            fillPattern=FillPattern.Solid),
          Line(points={{-40,60},{-12,60}}),
          Line(points={{-40,30},{-12,30}}),
          Line(points={{-40,0},{-12,0}}),
          Rectangle(extent={{-12,60},{12,-24}}, lineColor={191,0,0}, fillColor={191,0,0},
            fillPattern=FillPattern.Solid),
          Polygon(points={{-12,60},{-12,80},{-10,86},{-6,88},{0,90},{6,88},{10,86},{12,80},{12,60},{-12,60}},
            lineColor={0,0,0}, lineThickness=0.5),
          Text(extent={{102,140},{-18,90}}, textColor={0,0,0}, textString="T"),
          Line(points={{-12,60},{-12,-25}}, thickness=0.5),
          Line(points={{12,60},{12,-24}}, thickness=0.5),
          Line(points={{0,100},{0,50}}, color={0,0,127}),
          Text(extent={{-150,-110},{150,-150}}, textColor={0,0,255}, textString="%name")}));
    end TemperatureSensor;

    model Pump
      "Pump: pass-through with set flows; with pressure-driven flows, the flow at its head from the curve of
       Buildings.Fluid.Movers.Preconfigured.SpeedControlled_y (1.14, 1 and 0.42 times dp_nominal at 0, 1 and 2 times
       the nominal flow), scaled to the speed y by the affinity laws"
      extends PartialConserving(final GHyd=m_flow_nominal/dp_nominal);
      parameter Real dp_nominal(unit="Pa") = 3e4 "Pressure head at the nominal flow";
      parameter Real m_flow_nominal(unit="kg/s") = 1 "Nominal flow";
      parameter Real eta = 0.5 "Overall efficiency";
      Interfaces.RealInput y(unit="1") "Relative speed (pressure-driven flows)"
        annotation (Placement(transformation(extent={{-20,-20},{20,20}}, rotation=270, origin={0,120})));
      Real dp(unit="Pa") "Head";
      Real P(unit="W") "Electrical power";
    protected
      constant Real a = 1.14 "Head at zero flow, relative";
      constant Real b = 0.08 "Quadratic fit of the curve through (0, 1.14), (1, 1), (2, 0.42)";
      constant Real c = -0.22;
      Real x[nPorts_b] "Flow of each outlet relative to y*m_flow_nominal/nPorts_b";
    equation
      TOut = TIn;
      dp = sum(port_b[i].p for i in 1:nPorts_b)/nPorts_b - pIn;
      if pressureDriven then
        for i in 1:nPorts_b loop
          // beyond the shut-off head the flow stays at the top of the curve: the root takes a positive argument
          x[i] = (-b - sqrt(Utilities.positivePart(b^2 - 4*c*(a - (port_b[i].p - pIn)/dp_nominal/(y^2 + 1e-4)), 1e-3)))
            /(2*c);
          port_b[i].m_flow = -y*m_flow_nominal/nPorts_b*x[i];
        end for;
        // the forward flow and head only: while the pressures settle, the pump draws no negative power
        P = Utilities.positivePart(dp, 1)*mTra/rhoWat/eta;
      else
        x = zeros(nPorts_b);
        P = dp_nominal*m_flow/rhoWat/eta;
      end if;
      annotation (Icon(coordinateSystem(preserveAspectRatio=false, extent={{-100,-100},{100,100}}), graphics={
          Line(points={{0,100},{0,50}}, color={0,0,0}),
          Rectangle(extent={{-100,16},{100,-16}}, lineColor={0,0,0}, fillColor={0,127,255},
            fillPattern=FillPattern.HorizontalCylinder),
          Ellipse(extent={{-58,58},{58,-58}}, lineColor={0,0,0}, fillPattern=FillPattern.Sphere,
            fillColor={0,100,199}),
          Polygon(points={{0,50},{0,-50},{54,0},{0,50}}, lineColor={0,0,0}, pattern=LinePattern.None,
            fillPattern=FillPattern.HorizontalCylinder, fillColor={255,255,255}),
          Text(extent={{64,106},{114,92}}, textColor={0,0,127}, textString="P"),
          Text(extent={{-150,-110},{150,-150}}, textColor={0,0,255}, textString="%name")}));
    end Pump;

    model Valve
      "Two-way valve: sets the flow of its branch to y*m_flow_nominal (set flows), or opens to y as
       Buildings.Fluid.Actuators.Valves.TwoWayEqualPercentage, linearized (pressure-driven flows)"
      extends PartialConserving(final GHyd=GNom);
      parameter Real m_flow_nominal(unit="kg/s") "Nominal flow";
      parameter Real dpValve_nominal(unit="Pa") = 1e4 "Pressure drop of the open valve at the nominal flow";
      parameter Real dpFixed_nominal(unit="Pa") = 0 "Pressure drop of the pipes in series at the nominal flow";
      parameter Real R = 50 "Rangeability";
      parameter Real l = 1e-4 "Leakage";
      parameter Real delta0 = 0.01 "Linear range of the characteristic near closure";
      final parameter Real GNom(unit="kg/(s.Pa)") = m_flow_nominal/(dpValve_nominal + dpFixed_nominal)
        "Conductance of the open valve and its pipes";
      Interfaces.RealInput y(unit="1") "Flow relative to the nominal flow (set flows), or opening (pressure-driven)"
        annotation (Placement(transformation(extent={{-20,-20},{20,20}}, rotation=270, origin={0,120})));
      Real G(unit="kg/(s.Pa)") "Conductance (pressure-driven flows)";
    equation
      TOut = TIn;
      if pressureDriven then
        G = Utilities.valveConductance(Utilities.equalPercentage(Utilities.smoothLimit(y, 0, 1, 1e-3), R, l, delta0),
          m_flow_nominal, dpValve_nominal, dpFixed_nominal);
        for i in 1:nPorts_b loop
          port_b[i].m_flow = -G/nPorts_b*(pIn - port_b[i].p);
        end for;
      else
        G = 0;
        m_flow = y*m_flow_nominal;
      end if;
      annotation (Icon(coordinateSystem(preserveAspectRatio=false, extent={{-100,-100},{100,100}}), graphics={
          Rectangle(extent={{-100,40},{100,-40}}, lineColor={0,0,0}, fillPattern=FillPattern.HorizontalCylinder,
            fillColor={192,192,192}),
          Rectangle(extent={{-100,22},{100,-24}}, lineColor={0,0,0}, fillPattern=FillPattern.HorizontalCylinder,
            fillColor={0,127,255}),
          Rectangle(extent={{-60,40},{60,-40}}, fillColor={255,255,255}, fillPattern=FillPattern.Solid,
            pattern=LinePattern.None),
          Polygon(points={{0,0},{-76,60},{-76,-60},{0,0}}, lineColor={0,0,0}, fillColor={0,0,0},
            fillPattern=FillPattern.Solid),
          Polygon(points={{0,0},{76,60},{76,-60},{0,0}}, lineColor={0,0,0}, fillColor={255,255,255},
            fillPattern=FillPattern.Solid),
          Line(points={{0,40},{0,0}}),
          Line(points={{0,100},{0,40}}),
          Text(extent={{-150,-110},{150,-150}}, textColor={0,0,255}, textString="%name")}));
    end Valve;

    model ThreeWayValve
      "Mixing valve: the share y of the outlet flow comes from port_1 (supply), 1 - y from port_3 (set flows), or
       Buildings.Fluid.Actuators.Valves.ThreeWayEqualPercentageLinear, linearized: port_1 equal-percentage on y,
       port_3 linear on 1 - y (pressure-driven flows)"
      parameter Integer nPorts_1 = 1 "Number of connections of the supply inlet";
      parameter Integer nPorts_2 = 1 "Number of connections of the outlet";
      parameter Integer nPorts_3 = 1 "Number of connections of the bypass inlet";
      parameter Real m_flow_nominal(unit="kg/s") = 1 "Nominal flow";
      parameter Real m_flow_small(unit="kg/s") = 1e-6;
      parameter Boolean pressureDriven = false "true: flows from the pressures of the circuit" annotation (Evaluate=true);
      parameter Real tauHyd(unit="s") = 5 "Time constant of the pressure of the inlet nodes";
      parameter Real dpValve_nominal(unit="Pa") = 6000 "Pressure drop of the open path at the nominal flow";
      parameter Real dpFixed_nominal[2](each unit="Pa") = {0, 0} "Pressure drops in series with port_1 and port_3";
      parameter Real fraK = 0.7 "Kv of the bypass path relative to the supply path";
      parameter Real R = 50 "Rangeability";
      parameter Real l[2] = {0.01, 0.01} "Leakages of the supply and bypass paths";
      parameter Real delta0 = 0.01 "Linear range of the characteristic near closure";
      final parameter Real G1Nom(unit="kg/(s.Pa)") = m_flow_nominal/(dpValve_nominal + dpFixed_nominal[1])
        "Conductance of the open supply path";
      final parameter Real G3Nom(unit="kg/(s.Pa)") = m_flow_nominal/(dpValve_nominal/fraK^2 + dpFixed_nominal[2])
        "Conductance of the open bypass path";
      Interfaces.WaterInlet port_1[nPorts_1] "Supply inlet"
        annotation (Placement(transformation(extent={{-110,-10},{-90,10}})));
      Interfaces.WaterOutlet port_2[nPorts_2] "Mixed outlet"
        annotation (Placement(transformation(extent={{90,-10},{110,10}})));
      Interfaces.WaterInlet port_3[nPorts_3] "Bypass inlet"
        annotation (Placement(transformation(extent={{-10,-110},{10,-90}})));
      Interfaces.RealInput y(unit="1") "Share of the supply (set flows), or opening of the supply path, 0 to 1"
        annotation (Placement(transformation(extent={{-20,-20},{20,20}}, rotation=270, origin={0,120})));
      Real m_flow(unit="kg/s") "Outlet flow";
      Real m1(unit="kg/s") "Flow of the supply path";
      Real m3(unit="kg/s") "Flow of the bypass path";
      Real T1(unit="K") "Supply temperature";
      Real T3(unit="K") "Bypass temperature";
      Real p1(unit="Pa", start=0, fixed=pressureDriven) "Pressure of the supply inlet node";
      Real p3(unit="Pa", start=0, fixed=pressureDriven) "Pressure of the bypass inlet node";
      Real G1(unit="kg/(s.Pa)") "Conductance of the supply path";
      Real G3(unit="kg/(s.Pa)") "Conductance of the bypass path";
    protected
      Real ys = Utilities.smoothLimit(y, 0, 1, 1e-3);
      Real p2 = sum(port_2[i].p for i in 1:nPorts_2)/nPorts_2 "Pressure of the outlet node";
    equation
      m_flow = -sum(port_2[i].m_flow for i in 1:nPorts_2);
      for i in 1:nPorts_1 loop
        port_1[i].p = p1;
      end for;
      for i in 1:nPorts_3 loop
        port_3[i].p = p3;
      end for;
      if pressureDriven then
        T1 = (sum(Utilities.positivePart(port_1[i].m_flow, m_flow_small)*port_1[i].T for i in 1:nPorts_1)
          + m_flow_small*sum(port_1[i].T for i in 1:nPorts_1)/nPorts_1)
          /(sum(Utilities.positivePart(port_1[i].m_flow, m_flow_small) for i in 1:nPorts_1) + m_flow_small);
        T3 = (sum(Utilities.positivePart(port_3[i].m_flow, m_flow_small)*port_3[i].T for i in 1:nPorts_3)
          + m_flow_small*sum(port_3[i].T for i in 1:nPorts_3)/nPorts_3)
          /(sum(Utilities.positivePart(port_3[i].m_flow, m_flow_small) for i in 1:nPorts_3) + m_flow_small);
        G1 = Utilities.valveConductance(Utilities.equalPercentage(ys, R, l[1], delta0), m_flow_nominal,
          dpValve_nominal, dpFixed_nominal[1]);
        G3 = Utilities.valveConductance(l[2] + (1 - ys)*(1 - l[2]), m_flow_nominal, dpValve_nominal/fraK^2,
          dpFixed_nominal[2]);
        m1 = G1*(p1 - p2);
        m3 = G3*(p3 - p2);
        tauHyd*G1Nom*der(p1) = sum(port_1[i].m_flow for i in 1:nPorts_1) - m1;
        tauHyd*G3Nom*der(p3) = sum(port_3[i].m_flow for i in 1:nPorts_3) - m3;
        for i in 1:nPorts_2 loop
          port_2[i].m_flow = -(m1 + m3)/nPorts_2;
          port_2[i].T = (Utilities.positivePart(m1, 1e-5)*T1 + Utilities.positivePart(m3, 1e-5)*T3)
            /(Utilities.positivePart(m1, 1e-5) + Utilities.positivePart(m3, 1e-5));
        end for;
      else
        G1 = 0;
        G3 = 0;
        p1 = 0;
        p3 = 0;
        T1 = (sum(port_1[i].m_flow*port_1[i].T for i in 1:nPorts_1) + m_flow_small*sum(port_1[i].T for i in 1:nPorts_1)
          /nPorts_1)/(sum(port_1[i].m_flow for i in 1:nPorts_1) + m_flow_small);
        T3 = (sum(port_3[i].m_flow*port_3[i].T for i in 1:nPorts_3) + m_flow_small*sum(port_3[i].T for i in 1:nPorts_3)
          /nPorts_3)/(sum(port_3[i].m_flow for i in 1:nPorts_3) + m_flow_small);
        m1 = sum(port_1[i].m_flow for i in 1:nPorts_1);
        m3 = sum(port_3[i].m_flow for i in 1:nPorts_3);
        m1 + m3 = m_flow;
        m1 = y*m_flow;
        for i in 1:nPorts_2 loop
          port_2[i].T = y*T1 + (1 - y)*T3;
        end for;
      end if;
      annotation (Icon(coordinateSystem(preserveAspectRatio=false, extent={{-100,-100},{100,100}}), graphics={
          Rectangle(extent={{-100,40},{100,-40}}, lineColor={0,0,0}, fillPattern=FillPattern.HorizontalCylinder,
            fillColor={192,192,192}),
          Rectangle(extent={{-100,22},{100,-22}}, lineColor={0,0,0}, fillPattern=FillPattern.HorizontalCylinder,
            fillColor={0,127,255}),
          Rectangle(extent={{-60,40},{60,-40}}, fillColor={255,255,255}, fillPattern=FillPattern.Solid,
            pattern=LinePattern.None),
          Polygon(points={{0,0},{-76,60},{-76,-60},{0,0}}, lineColor={0,0,0}, fillColor={0,0,0},
            fillPattern=FillPattern.Solid),
          Polygon(points={{0,0},{76,60},{76,-60},{0,0}}, lineColor={0,0,0}, fillColor={255,255,255},
            fillPattern=FillPattern.Solid),
          Rectangle(extent={{-40,-56},{40,-100}}, lineColor={0,0,0}, fillPattern=FillPattern.VerticalCylinder,
            fillColor={192,192,192}),
          Rectangle(extent={{-22,-56},{22,-100}}, lineColor={0,0,0}, fillPattern=FillPattern.VerticalCylinder,
            fillColor={0,127,255}),
          Polygon(points={{0,0},{60,-76},{-60,-76},{0,0}}, lineColor={0,0,0}, fillColor={0,0,0},
            fillPattern=FillPattern.Solid),
          Line(points={{0,40},{0,0}}),
          Line(points={{0,100},{0,40}}),
          Text(extent={{-150,150},{150,110}}, textColor={0,0,255}, textString="%name")}));
    end ThreeWayValve;

    model Junction
      "Split valve: its inlets (port_1) mix, its outlets (port_2, port_3) leave at the mixed temperature; with
       pressure-driven flows the resistance of Buildings' Junction (dp_nominal[1] at m_flow_nominal[1], linearized) is
       placed on each outlet"
      parameter Integer nPorts_1 = 1 "Number of connections of the inlet";
      parameter Integer nPorts_2 = 1 "Number of connections of the outlet";
      parameter Integer nPorts_3 = 1 "Number of connections of the second outlet";
      parameter Real m_flow_small(unit="kg/s") = 1e-6;
      parameter Boolean pressureDriven = false "true: flows from the pressures of the circuit" annotation (Evaluate=true);
      parameter Real tauHyd(unit="s") = 5 "Time constant of the pressure of the inlet node";
      parameter Real dp_nominal[3](each unit="Pa") = {5000, -1, -1} "Pressure drops of Buildings' Junction";
      parameter Real m_flow_nominal[3](each unit="kg/s") = 0.15*{1, -1, -1} "Nominal flows of Buildings' Junction";
      parameter Real dpLink(unit="Pa") = 1000 "Pressure drop at the nominal flow when dp_nominal[1] is not positive";
      final parameter Real G(unit="kg/(s.Pa)") = abs(m_flow_nominal[1])/max(dp_nominal[1], dpLink)
        "Conductance of each outlet (dp_nominal[1], at least dpLink)";
      Interfaces.WaterInlet port_1[nPorts_1] "Inlets"
        annotation (Placement(transformation(extent={{-110,-10},{-90,10}})));
      Interfaces.WaterOutlet port_2[nPorts_2] "Outlet"
        annotation (Placement(transformation(extent={{90,-10},{110,10}})));
      Interfaces.WaterOutlet port_3[nPorts_3] "Second outlet (bypass)"
        annotation (Placement(transformation(extent={{-10,-110},{10,-90}})));
      Real T(unit="K") "Mixed temperature";
      Real pIn(unit="Pa", start=0, fixed=pressureDriven) "Pressure of the inlet node";
    equation
      for i in 1:nPorts_1 loop
        port_1[i].p = pIn;
      end for;
      T = if pressureDriven then (sum(Utilities.positivePart(port_1[i].m_flow, m_flow_small)*port_1[i].T
        for i in 1:nPorts_1) + m_flow_small*sum(port_1[i].T for i in 1:nPorts_1)/nPorts_1)
        /(sum(Utilities.positivePart(port_1[i].m_flow, m_flow_small) for i in 1:nPorts_1) + m_flow_small)
        else (sum(port_1[i].m_flow*port_1[i].T for i in 1:nPorts_1) + m_flow_small*sum(port_1[i].T for i in 1:nPorts_1)
        /nPorts_1)/(sum(port_1[i].m_flow for i in 1:nPorts_1) + m_flow_small);
      for i in 1:nPorts_2 loop
        port_2[i].T = T;
      end for;
      for i in 1:nPorts_3 loop
        port_3[i].T = T;
      end for;
      if pressureDriven then
        tauHyd*G*(nPorts_2 + nPorts_3)*der(pIn) = sum(port_1[i].m_flow for i in 1:nPorts_1)
          + sum(port_2[i].m_flow for i in 1:nPorts_2) + sum(port_3[i].m_flow for i in 1:nPorts_3);
        for i in 1:nPorts_2 loop
          port_2[i].m_flow = -G*(pIn - port_2[i].p);
        end for;
        for i in 1:nPorts_3 loop
          port_3[i].m_flow = -G*(pIn - port_3[i].p);
        end for;
      else
        pIn = 0;
        sum(port_1[i].m_flow for i in 1:nPorts_1) + sum(port_2[i].m_flow for i in 1:nPorts_2)
          + sum(port_3[i].m_flow for i in 1:nPorts_3) = 0;
      end if;
      annotation (Icon(coordinateSystem(preserveAspectRatio=false, extent={{-100,-100},{100,100}}), graphics={
          Polygon(points={{-100,-46},{-32,-40},{-32,-100},{30,-100},{30,-36},{100,-30},{100,38},{-100,52},{-100,-46}},
            lineColor={0,0,0}, fillColor={175,175,175}, fillPattern=FillPattern.Solid),
          Polygon(points={{-100,-34},{-18,-28},{-18,-100},{18,-100},{18,-26},{100,-20},{100,22},{-100,38},{-100,-34}},
            lineColor={0,0,0}, fillPattern=FillPattern.HorizontalCylinder, fillColor={0,128,255}),
          Text(extent={{-151,142},{149,102}}, textColor={0,0,255}, textString="%name")}));
    end Junction;

    model Junction2 "Split valve without bypass: its inlets (port_1) mix, its outlets (port_2) leave at the mixed temperature"
      parameter Integer nPorts_1 = 1 "Number of connections of the inlet";
      parameter Integer nPorts_2 = 1 "Number of connections of the outlet";
      parameter Real m_flow_small(unit="kg/s") = 1e-6;
      parameter Boolean pressureDriven = false "true: flows from the pressures of the circuit" annotation (Evaluate=true);
      parameter Real tauHyd(unit="s") = 5 "Time constant of the pressure of the inlet node";
      parameter Real dp_nominal[3](each unit="Pa") = {5000, -1, -1} "Pressure drops of Buildings' Junction";
      parameter Real m_flow_nominal[3](each unit="kg/s") = 0.15*{1, -1, -1} "Nominal flows of Buildings' Junction";
      parameter Real dpLink(unit="Pa") = 1000 "Pressure drop at the nominal flow when dp_nominal[1] is not positive";
      final parameter Real G(unit="kg/(s.Pa)") = abs(m_flow_nominal[1])/max(dp_nominal[1], dpLink)
        "Conductance of each outlet (dp_nominal[1], at least dpLink)";
      Interfaces.WaterInlet port_1[nPorts_1] "Inlets"
        annotation (Placement(transformation(extent={{-110,-10},{-90,10}})));
      Interfaces.WaterOutlet port_2[nPorts_2] "Outlets"
        annotation (Placement(transformation(extent={{90,-10},{110,10}})));
      Real T(unit="K") "Mixed temperature";
      Real pIn(unit="Pa", start=0, fixed=pressureDriven) "Pressure of the inlet node";
    equation
      for i in 1:nPorts_1 loop
        port_1[i].p = pIn;
      end for;
      T = if pressureDriven then (sum(Utilities.positivePart(port_1[i].m_flow, m_flow_small)*port_1[i].T
        for i in 1:nPorts_1) + m_flow_small*sum(port_1[i].T for i in 1:nPorts_1)/nPorts_1)
        /(sum(Utilities.positivePart(port_1[i].m_flow, m_flow_small) for i in 1:nPorts_1) + m_flow_small)
        else (sum(port_1[i].m_flow*port_1[i].T for i in 1:nPorts_1) + m_flow_small*sum(port_1[i].T for i in 1:nPorts_1)
        /nPorts_1)/(sum(port_1[i].m_flow for i in 1:nPorts_1) + m_flow_small);
      for i in 1:nPorts_2 loop
        port_2[i].T = T;
      end for;
      if pressureDriven then
        tauHyd*G*nPorts_2*der(pIn) = sum(port_1[i].m_flow for i in 1:nPorts_1) + sum(port_2[i].m_flow for i in 1:nPorts_2);
        for i in 1:nPorts_2 loop
          port_2[i].m_flow = -G*(pIn - port_2[i].p);
        end for;
      else
        pIn = 0;
        sum(port_1[i].m_flow for i in 1:nPorts_1) + sum(port_2[i].m_flow for i in 1:nPorts_2) = 0;
      end if;
      annotation (Icon(coordinateSystem(preserveAspectRatio=false, extent={{-100,-100},{100,100}}), graphics={
          Polygon(points={{-100,-40},{100,-40},{100,40},{-100,40},{-100,-40}}, lineColor={0,0,0},
            fillColor={175,175,175}, fillPattern=FillPattern.Solid),
          Polygon(points={{-100,-22},{100,-22},{100,22},{-100,22},{-100,-22}}, lineColor={0,0,0},
            fillPattern=FillPattern.HorizontalCylinder, fillColor={0,128,255}),
          Ellipse(extent={{-12,12},{12,-12}}, lineColor={0,0,0}, fillColor={0,0,0}, fillPattern=FillPattern.Solid),
          Text(extent={{-151,142},{149,102}}, textColor={0,0,255}, textString="%name")}));
    end Junction2;

    function radiatorConductance
      "UAEle of Buildings RadiatorEN442_2: the conductance of each element giving the nominal power (bisections)"
      input Real Q_flow_nominal(unit="W");
      input Real T_a_nominal(unit="K");
      input Real T_b_nominal(unit="K");
      input Real TAir_nominal(unit="K");
      input Real TRad_nominal(unit="K");
      input Real fraRad;
      input Real n;
      input Integer nEle;
      output Real UAEle(unit="W/K");
    protected
      Real m_flow;
      Real UALow;
      Real UAHigh;
      Real TUp;
      Real TLow;
      Real THigh;
      Real TWat;
      Real Q;
      Real QEle;
      Real residual;
    algorithm
      m_flow := Q_flow_nominal/cpWat/(T_a_nominal - T_b_nominal);
      UAEle := Q_flow_nominal/((T_a_nominal + T_b_nominal)/2 - ((1 - fraRad)*TAir_nominal + fraRad*TRad_nominal))^n/nEle;
      UALow := UAEle/10;
      UAHigh := UAEle*10;
      for iteration in 1:80 loop
        UAEle := (UALow + UAHigh)/2;
        // power of the radiator: the water of each element is at the temperature it leaves with
        TUp := T_a_nominal;
        Q := 0;
        for i in 1:nEle loop
          TLow := min(TAir_nominal, TRad_nominal);
          THigh := TUp;
          for k in 1:80 loop
            TWat := (TLow + THigh)/2;
            QEle := UAEle*(fraRad*max(TWat - TRad_nominal, 0)^n + (1 - fraRad)*max(TWat - TAir_nominal, 0)^n);
            residual := TWat - TUp + QEle/m_flow/cpWat;
            if residual > 0 then
              THigh := TWat;
            else
              TLow := TWat;
            end if;
          end for;
          Q := Q + UAEle*(fraRad*max(TWat - TRad_nominal, 0)^n + (1 - fraRad)*max(TWat - TAir_nominal, 0)^n);
          TUp := TWat;
        end for;
        if Q > Q_flow_nominal then
          UAHigh := UAEle;
        else
          UALow := UAEle;
        end if;
      end for;
    end radiatorConductance;

    model Radiator "EN 442 radiator (Buildings RadiatorEN442_2): nEle water and metal elements in series"
      extends PartialConserving(final GHyd=m_flow_nominal/dp_nominal);
      parameter Real dp_nominal(unit="Pa") = 2000 "Pressure drop at the nominal flow, linearized (pressure-driven flows)";
      parameter Real Q_flow_nominal(unit="W") "Nominal heating power"
        annotation (Evaluate=true);
      parameter Real T_a_nominal(unit="K") "Water inlet temperature at nominal conditions"
        annotation (Evaluate=true);
      parameter Real T_b_nominal(unit="K") "Water outlet temperature at nominal conditions"
        annotation (Evaluate=true);
      parameter Real TAir_nominal(unit="K") = 293.15 "Air temperature at nominal conditions"
        annotation (Evaluate=true);
      parameter Real TRad_nominal(unit="K") = TAir_nominal "Radiative temperature at nominal conditions"
        annotation (Evaluate=true);
      parameter Real n = 1.24 "Exponent of the EN 442 power law"
        annotation (Evaluate=true);
      parameter Real fraRad = 0.35 "Radiant share of the heat output"
        annotation (Evaluate=true);
      parameter Integer nEle = 5 "Number of elements"
        annotation (Evaluate=true);
      parameter Real VWat(unit="m3") = 5.8e-6*abs(Q_flow_nominal) "Water volume";
      parameter Real mDry(unit="kg") = 0.0263*abs(Q_flow_nominal) "Dry mass lumped to the water";
      parameter Real T_start(unit="K") = 293.15 "Initial water temperature";
      parameter Real dT0(unit="K") = 0.05 "Regularisation of the power law around a zero temperature difference";
      parameter Real UAEle(unit="W/K") = radiatorConductance(Q_flow_nominal, T_a_nominal, T_b_nominal, TAir_nominal,
        TRad_nominal, fraRad, n, nEle) "Conductance of each element";
      parameter Real C(unit="J/K") = rhoWat*VWat*cpWat + 500*mDry "Heat capacity of the water and of the dry mass";
      final parameter Real m_flow_nominal(unit="kg/s") = abs(Q_flow_nominal/cpWat/(T_a_nominal - T_b_nominal))
        "Nominal flow";
      Real T[nEle](each unit="K", each start=T_start, each fixed=true) "Water temperature of each element";
      Interfaces.HeatPort heatPortCon "Convective heat to the room air"
        annotation (Placement(transformation(extent={{-30,62},{-10,82}})));
      Interfaces.HeatPort heatPortRad "Radiative heat to the room surfaces"
        annotation (Placement(transformation(extent={{10,62},{30,82}})));
      Real Q_flow(unit="W") "Heat output";
    protected
      Real QCon[nEle](each unit="W") "Convective heat output of each element";
      Real QRad[nEle](each unit="W") "Radiative heat output of each element";
      Real TUp[nEle](each unit="K") "Temperature of the water entering each element";
    equation
      for i in 1:nEle loop
        TUp[i] = if i == 1 then TIn else T[max(i - 1, 1)];
        QCon[i] = (1 - fraRad)*UAEle*(T[i] - heatPortCon.T)*((T[i] - heatPortCon.T)^2 + dT0^2)^((n - 1)/2);
        QRad[i] = fraRad*UAEle*(T[i] - heatPortRad.T)*((T[i] - heatPortRad.T)^2 + dT0^2)^((n - 1)/2);
        der(T[i]) = (mTra*cpWat*(TUp[i] - T[i]) - QCon[i] - QRad[i])*nEle/C;
      end for;
      TOut = T[nEle];
      if pressureDriven then
        for i in 1:nPorts_b loop
          port_b[i].m_flow = -GHyd/nPorts_b*(pIn - port_b[i].p);
        end for;
      end if;
      Q_flow = sum(QCon) + sum(QRad);
      heatPortCon.Q_flow = -sum(QCon);
      heatPortRad.Q_flow = -sum(QRad);
      annotation (Icon(coordinateSystem(preserveAspectRatio=false, extent={{-100,-100},{100,100}}), graphics={
          Rectangle(extent={{-95,6},{106,-4}}, lineColor={0,0,255}, pattern=LinePattern.None, fillColor={0,0,255},
            fillPattern=FillPattern.Solid),
          Rectangle(extent={{-102,-4},{-2,6}}, lineColor={0,0,255}, pattern=LinePattern.None, fillColor={255,0,0},
            fillPattern=FillPattern.Solid),
          Rectangle(extent={{-80,60},{80,-60}}, lineColor={0,0,0}, fillColor={95,95,95},
            fillPattern=FillPattern.Solid),
          Line(points={{-66,30},{66,30}}),
          Line(points={{-66,2},{66,2}}),
          Line(points={{-66,-30},{66,-30}}),
          Line(points={{-66,60},{-66,-60}}),
          Line(points={{66,60},{66,-60}}),
          Text(extent={{-150,-110},{150,-150}}, textColor={0,0,255}, textString="%name")}));
    end Radiator;

    model Boiler
      "Boiler (Buildings BoilerPolynomial): water and metal heated by the part load ratio y; with set flows, the
       reference of its circuit (no mass balance)"
      extends PartialFlow(final GHyd=m_flow_nominal/dp_nominal);
      parameter Real m_flow_nominal(unit="kg/s") = Q_flow_nominal/cpWat/20 "Nominal flow (pressure-driven flows)";
      parameter Real dp_nominal(unit="Pa") = 5000 "Pressure drop at the nominal flow (pressure-driven flows)";
      parameter Real deltaM = 0.1 "Regularization of the quadratic flow law below deltaM*m_flow_nominal";
      parameter Real Q_flow_nominal(unit="W") "Nominal heating power";
      parameter Integer effCur = Types.EfficiencyCurves.Constant "Efficiency curve";
      parameter Real a[:] = {0.9} "Coefficients of the efficiency curve (Buildings)";
      parameter Real T_nominal(unit="K") = 353.15 "Temperature used to compute the nominal efficiency";
      parameter Real VWat(unit="m3") = 1.5e-6*Q_flow_nominal "Water volume";
      parameter Real mDry(unit="kg") = 1.5e-3*Q_flow_nominal "Dry mass";
      parameter Real UA(unit="W/K") = 2*1e-4*Q_flow_nominal
        "Heat loss conductance to the boiler room (Buildings 13 BoilerPolynomial counts its UA loss twice)";
      parameter Real TAmb(unit="K") = 288.15 "Temperature of the boiler room";
      parameter Real T_start(unit="K") = 293.15 "Initial water temperature";
      parameter Real C(unit="J/K") = rhoWat*VWat*cpWat + 500*mDry "Heat capacity of the water and of the dry mass";
      Interfaces.RealInput y(unit="1") "Part load ratio, 0 to 1"
        annotation (Placement(transformation(extent={{-140,60},{-100,100}})));
      Real T(unit="K", start=T_start, fixed=true) "Water temperature";
      Real EFue(unit="kWh", start=0, fixed=true) "Fuel meter";
      Real QFue(unit="W") "Fuel power";
      Real QWat(unit="W") "Heat to the water";
      Real eta "Efficiency";
    protected
      parameter Real aPad[6] = cat(1, a, zeros(6 - size(a, 1))) "Coefficients padded with zeros";
      parameter Real eta_nominal = if effCur == Types.EfficiencyCurves.QuadraticLinear then aPad[1] + aPad[2] + aPad[3]
        + (aPad[4] + aPad[5] + aPad[6])*T_nominal else sum(aPad) "Efficiency at nominal conditions";
    equation
      // the reference of its circuit: no mass balance (the circuit closes it), the circuit flows set by its valves
      QFue = y*Q_flow_nominal/eta_nominal;
      eta = if effCur == Types.EfficiencyCurves.QuadraticLinear then aPad[1] + aPad[2]*y + aPad[3]*y^2
        + (aPad[4] + aPad[5]*y + aPad[6]*y^2)*T else aPad[1] + aPad[2]*y + aPad[3]*y^2 + aPad[4]*y^3 + aPad[5]*y^4
        + aPad[6]*y^5;
      QWat = eta*QFue + UA*(TAmb - T);
      C*der(T) = mTra*cpWat*(TIn - T) + QWat;
      der(EFue) = QFue/3.6e6;
      TOut = T;
      if pressureDriven then
        for i in 1:nPorts_b loop
          port_b[i].m_flow = -Utilities.quadraticFlow(pIn - port_b[i].p, m_flow_nominal/nPorts_b, dp_nominal, deltaM);
        end for;
      end if;
      annotation (Icon(coordinateSystem(preserveAspectRatio=false, extent={{-100,-100},{100,100}}), graphics={
          Rectangle(extent={{-70,60},{70,-60}}, lineColor={0,0,255}, pattern=LinePattern.None,
            fillColor={95,95,95}, fillPattern=FillPattern.Solid),
          Rectangle(extent={{-101,5},{100,-4}}, lineColor={0,0,255}, pattern=LinePattern.None, fillColor={0,0,255},
            fillPattern=FillPattern.Solid),
          Rectangle(extent={{0,-4},{100,5}}, lineColor={0,0,255}, pattern=LinePattern.None, fillColor={255,0,0},
            fillPattern=FillPattern.Solid),
          Polygon(points={{0,-34},{-12,-52},{14,-52},{0,-34}}, pattern=LinePattern.None, fillColor={255,255,0},
            fillPattern=FillPattern.Solid, lineColor={0,0,0}),
          Line(points={{-100,80},{-80,80},{-80,-44},{-6,-44}}),
          Text(extent={{-38,146},{-158,96}}, textColor={0,0,0}, textString="y"),
          Text(extent={{-150,-110},{150,-150}}, textColor={0,0,255}, textString="%name")}));
    end Boiler;

    package HeatPumps "Performance data of heat pumps (Buildings.Fluid.HeatPumps.ModularReversible.Data.TableData2D)"
      package Vitocal251A08 "Viessmann Vitocal 251-A08, EN 14511"
        constant Real TSou[9](each unit="K") = {253.15, 258.15, 266.15, 275.15, 280.15, 283.15, 293.15, 303.15, 308.15}
          "Source temperatures (columns)";
        constant Real TCon[5](each unit="K") = {308.15, 318.15, 328.15, 338.15, 343.15} "Condenser outlet (rows)";
        constant Real QHea[5, 9](each unit="W") = {{4490, 5170, 6470, 6790, 8000, 10210, 12330, 12310, 13090},
          {4230, 4900, 6260, 6780, 8370, 9970, 11520, 13040, 12640}, {3780, 4710, 6030, 6830, 8380, 9940, 11500, 13070,
          13110}, {0, 3170, 4610, 6320, 8140, 9550, 11290, 12100, 12180}, {0, 0, 3830, 5560, 7600, 8700, 11290, 12500,
          12590}} "Heating capacity";
        constant Real PEle[5, 9](each unit="W") = {{2128, 2238, 2396, 1835, 1633, 2006, 1720, 1465, 1558},
          {2299, 2402, 2641, 2173, 2244, 2462, 2110, 1734, 1584}, {2305, 2631, 2899, 2493, 2669, 2915, 2556, 2164, 2081},
          {0, 2032, 2478, 2760, 3095, 3375, 3085, 2521, 2511}, {0, 0, 2201, 2699, 3193, 3398, 3330, 2822, 2817}}
          "Electrical power";
        constant Real mCon_flow_nominal(unit="kg/s") = 5600/5/4184 "Nominal condenser flow of the record";

        function interpolate "Linear interpolation in the table, as CombiTable2Ds (rows: condenser, columns: source)"
          input Real TConOut(unit="K");
          input Real TSource(unit="K");
          input Boolean heating "true: heating capacity, false: electrical power";
          output Real y;
        protected
          Real row[5] "Values of each row at the source temperature";
          Real w;
        algorithm
          for r in 1:5 loop
            row[r] := if heating then QHea[r, 1] else PEle[r, 1];
            for j in 1:8 loop
              if TSource > TSou[j] then
                w := min((TSource - TSou[j])/(TSou[j + 1] - TSou[j]), 1);
                row[r] := if heating then QHea[r, j] + w*(QHea[r, j + 1] - QHea[r, j]) else PEle[r, j]
                  + w*(PEle[r, j + 1] - PEle[r, j]);
              end if;
            end for;
          end for;
          y := row[1];
          for r in 1:4 loop
            if TConOut > TCon[r] then
              w := min((TConOut - TCon[r])/(TCon[r + 1] - TCon[r]), 1);
              y := row[r] + w*(row[r + 1] - row[r]);
            end if;
          end for;
        end interpolate;

        function smoothTable
          "Quadratic in the condenser temperature through the rows at 35, 45 and 55 degC, linear between the source
           columns with the kinks smoothed over dTSou: a differentiable version of the table"
          input Real TConOut(unit="K");
          input Real TSource(unit="K");
          input Boolean heating "true: heating capacity, false: electrical power";
          input Real dTSou(unit="K") = 1 "Smoothing of the kinks of the interpolation in the source temperature";
          output Real y;
        protected
          Real v[9] "Value at each source temperature";
          Real L[3] "Lagrange basis in the condenser temperature";
        algorithm
          L[1] := (TConOut - TCon[2])*(TConOut - TCon[3])/((TCon[1] - TCon[2])*(TCon[1] - TCon[3]));
          L[2] := (TConOut - TCon[1])*(TConOut - TCon[3])/((TCon[2] - TCon[1])*(TCon[2] - TCon[3]));
          L[3] := (TConOut - TCon[1])*(TConOut - TCon[2])/((TCon[3] - TCon[1])*(TCon[3] - TCon[2]));
          for j in 1:9 loop
            v[j] := if heating then L[1]*QHea[1, j] + L[2]*QHea[2, j] + L[3]*QHea[3, j] else L[1]*PEle[1, j]
              + L[2]*PEle[2, j] + L[3]*PEle[3, j];
          end for;
          y := v[1] + (v[2] - v[1])/(TSou[2] - TSou[1])*(TSource - TSou[1]);
          for i in 2:8 loop
            y := y + ((v[i + 1] - v[i])/(TSou[i + 1] - TSou[i]) - (v[i] - v[i - 1])/(TSou[i] - TSou[i - 1]))
              *Utilities.positivePart(TSource - TSou[i], dTSou);
          end for;
        end smoothTable;
      end Vitocal251A08;
    end HeatPumps;

    model HeatPump
      "Air-to-water heat pump (Buildings ModularReversible AirToWaterTableData2D, Vitocal 251-A08 scaled to its
       capacity) charging a mixed buffer; with set flows, the reference of its circuit (no mass balance)"
      extends PartialFlow(final GHyd=GLink);
      parameter Real m_flow_nominal(unit="kg/s") = Q_flow_nominal/cpWat/5 "Nominal flow of the heating circuit";
      parameter Real dpLink(unit="Pa") = 1000
        "Pressure drop at the nominal flow (pressure-driven flows; the heating side of Buildings has none)";
      final parameter Real GLink(unit="kg/(s.Pa)") = m_flow_nominal/dpLink;
      parameter Real Q_flow_nominal(unit="W") "Heating capacity at the design outdoor and supply temperatures"
        annotation (Evaluate=true);
      parameter Real TSet(unit="K") = 318.15 "Supply temperature at design conditions"
        annotation (Evaluate=true);
      parameter Real TOutDes(unit="K") = 265.15 "Design outdoor temperature"
        annotation (Evaluate=true);
      parameter Boolean useStorageTank = false "Buffer tank; a hydraulic separator otherwise";
      parameter Real VTan(unit="m3") = 0.1 "Volume of the buffer tank";
      parameter Real hTan(unit="m") = 0.8 "Height of the buffer tank";
      parameter Real dIns(unit="m") = 0.1 "Insulation thickness of the buffer tank";
      parameter Real kIns(unit="W/(m.K)") = 0.04 "Insulation conductivity";
      parameter Real TAmb(unit="K") = 288.15 "Temperature around the buffer";
      parameter Real tauCon(unit="s") = 30 "Time constant of the condenser";
      parameter Real dTSou(unit="K") = 1 "Smoothing of the table interpolation in the source temperature";
      parameter Real scaFac = Q_flow_nominal/HeatPumps.Vitocal251A08.interpolate(TSet, TOutDes, true)
        "Scaling of the table data to the capacity";
      parameter Real mCon_flow(unit="kg/s") = HeatPumps.Vitocal251A08.mCon_flow_nominal*scaFac "Condenser flow";
      parameter Real dTCon(unit="K") = Q_flow_nominal/cpWat/mCon_flow "Condenser outlet above the buffer at full speed";
      parameter Real VWat(unit="m3") = if useStorageTank then VTan else 1.5e-5*Q_flow_nominal "Water volume";
      parameter Real UA(unit="W/K") = if useStorageTank then kIns/dIns*(2*pi*sqrt(VTan/(pi*hTan))*hTan
        + 2*pi*VTan/(pi*hTan)) else 0 "Heat loss conductance of the buffer";
      parameter Real C(unit="J/K") = (rhoWat*VWat + mCon_flow*tauCon)*cpWat "Heat capacity of the buffer and condenser";
      parameter Real T_start(unit="K") = TSet "Initial buffer temperature";
      Interfaces.RealInput y(unit="1") "Compressor speed, 0 to 1"
        annotation (Placement(transformation(extent={{-140,0},{-100,40}})));
      Interfaces.WeatherBusIn weaBus "Weather: the source is the outdoor air"
        annotation (Placement(transformation(extent={{-110,-90},{-90,-70}})));
      Real T(unit="K", start=T_start, fixed=true) "Buffer temperature";
      Real EEle(unit="kWh", start=0, fixed=true) "Electricity meter";
      Real QCon(unit="W") "Heat to the water";
      Real PEle(unit="W") "Electrical power of the compressor";
      Real COP(unit="1") "Coefficient of performance QCon/PEle at the current condenser and source temperatures";
      Real TConOut(unit="K") "Condenser outlet temperature";
    equation
      TConOut = T + dTCon*y;
      QCon = y*scaFac*HeatPumps.Vitocal251A08.smoothTable(TConOut, weaBus.TDryBul, true, dTSou);
      PEle = y*scaFac*HeatPumps.Vitocal251A08.smoothTable(TConOut, weaBus.TDryBul, false, dTSou);
      // QCon and PEle both scale with y: their ratio is defined at every speed, also when the compressor is off
      COP = HeatPumps.Vitocal251A08.smoothTable(TConOut, weaBus.TDryBul, true, dTSou)
        /HeatPumps.Vitocal251A08.smoothTable(TConOut, weaBus.TDryBul, false, dTSou);
      C*der(T) = mTra*cpWat*(TIn - T) + QCon + UA*(TAmb - T);
      der(EEle) = PEle/3.6e6;
      TOut = T;
      if pressureDriven then
        for i in 1:nPorts_b loop
          port_b[i].m_flow = -GLink/nPorts_b*(pIn - port_b[i].p);
        end for;
      end if;
      annotation (Icon(coordinateSystem(preserveAspectRatio=false, extent={{-100,-100},{100,100}}), graphics={
          Rectangle(extent={{-102,100},{100,-100}}, lineColor={0,0,0}, fillColor={255,255,255},
            fillPattern=FillPattern.Solid),
          Rectangle(extent={{-16,60},{16,-60}}, fillColor={170,213,255}, fillPattern=FillPattern.Solid,
            lineColor={0,0,0}, origin={0,-64}, rotation=90),
          Rectangle(extent={{-16,60},{16,-60}}, fillColor={238,46,47}, fillPattern=FillPattern.Solid,
            lineColor={0,0,0}, origin={0,60}, rotation=90),
          Line(points={{-9,40},{9,40},{-5,-2},{9,-40},{-9,-40}}, color={0,0,0}, origin={-3,-60}, rotation=-90),
          Line(points={{9,40},{-9,40},{5,-2},{-9,-40},{9,-40}}, color={0,0,0}, origin={-5,56}, rotation=-90),
          Rectangle(extent={{-60,42},{60,-46}}, fillColor={0,0,0}, fillPattern=FillPattern.Solid,
            pattern=LinePattern.None),
          Line(points={{-42,72},{34,72}}, color={0,0,0}, arrow={Arrow.None,Arrow.Filled}, thickness=0.5),
          Line(points={{-38,0},{38,0}}, color={0,0,0}, arrow={Arrow.None,Arrow.Filled}, thickness=0.5,
            origin={0,-74}, rotation=180),
          Text(extent={{-96,28},{-74,10}}, textColor={0,0,127}, textString="y"),
          Rectangle(extent={{34,42},{38,-46}}, lineColor={0,0,0}, fillColor={255,255,255},
            fillPattern=FillPattern.Solid),
          Ellipse(extent={{14,22},{58,-20}}, lineColor={0,0,0}, fillColor={255,255,255},
            fillPattern=FillPattern.Solid),
          Polygon(points={{36,22},{18,-10},{54,-10},{36,22}}, lineColor={0,0,0}, fillColor={255,255,255},
            fillPattern=FillPattern.Solid),
          Rectangle(extent={{-46,42},{-42,-46}}, lineColor={0,0,0}, fillColor={255,255,255},
            fillPattern=FillPattern.Solid),
          Polygon(points={{-44,2},{-54,-10},{-34,-10},{-44,2}}, lineColor={0,0,0}, fillColor={255,255,255},
            fillPattern=FillPattern.Solid),
          Polygon(points={{-44,2},{-54,12},{-34,12},{-44,2}}, lineColor={0,0,0}, fillColor={255,255,255},
            fillPattern=FillPattern.Solid),
          Text(extent={{-150,150},{150,110}}, textColor={0,0,255}, textString="%name")}));
    end HeatPump;
  end Hydronics;

  package Ventilation "Mechanical ventilation (after trano's Buildings system D)"
    connector AirInlet "Air port, inlet: the temperature of the air crossing it and the speed of its fan"
      flow Real m_flow(unit="kg/s") "Mass flow rate into the component";
      Real T(unit="K") "Temperature of the air crossing the port";
      Interfaces.RealInput y(unit="1") "Relative speed of the fan moving the air";
      annotation (Icon(coordinateSystem(preserveAspectRatio=false, extent={{-100,-100},{100,100}}), graphics={
          Ellipse(extent={{-100,100},{100,-100}}, lineColor={0,127,255}, fillColor={0,127,255},
            fillPattern=FillPattern.Solid)}));
    end AirInlet;

    connector AirOutlet "Air port, outlet: the temperature of the air crossing it and the speed of its fan"
      flow Real m_flow(unit="kg/s") "Mass flow rate into the component";
      Real T(unit="K") "Temperature of the air crossing the port";
      Interfaces.RealOutput y(unit="1") "Relative speed of the fan moving the air";
      annotation (Icon(coordinateSystem(preserveAspectRatio=false, extent={{-100,-100},{100,100}}), graphics={
          Ellipse(extent={{-100,100},{100,-100}}, lineColor={0,127,255}, fillColor={0,127,255},
            fillPattern=FillPattern.Solid),
          Ellipse(extent={{-80,80},{80,-80}}, lineColor={0,127,255}, fillColor={255,255,255},
            fillPattern=FillPattern.Solid)}));
    end AirOutlet;

    model Duct "Duct carrying y*m_flow_nominal: y is the relative speed of the fan of its unit"
      parameter Integer nPorts_a = 1 "Number of connections of the inlet";
      parameter Integer nPorts_b = 1 "Number of connections of the outlet";
      parameter Real m_flow_nominal(unit="kg/s") "Nominal flow";
      AirInlet port_a[nPorts_a]
        annotation (Placement(transformation(extent={{-110,-10},{-90,10}})));
      AirOutlet port_b[nPorts_b]
        annotation (Placement(transformation(extent={{90,-10},{110,10}})));
      Real m_flow(unit="kg/s") "Flow through the duct";
    equation
      m_flow = sum(port_a[i].m_flow for i in 1:nPorts_a);
      m_flow = port_a[1].y*m_flow_nominal;
      m_flow + sum(port_b[i].m_flow for i in 1:nPorts_b) = 0;
      for i in 1:nPorts_b loop
        port_b[i].T = port_a[1].T;
        port_b[i].y = port_a[1].y;
      end for;
      annotation (Icon(coordinateSystem(preserveAspectRatio=false, extent={{-100,-100},{100,100}}), graphics={
          Rectangle(extent={{-100,40},{100,-40}}, lineColor={0,0,0}, fillPattern=FillPattern.HorizontalCylinder,
            fillColor={192,192,192}),
          Rectangle(extent={{-100,22},{100,-24}}, lineColor={0,0,0}, fillPattern=FillPattern.HorizontalCylinder,
            fillColor={0,127,0}),
          Text(extent={{-150,-110},{150,-150}}, textColor={0,0,255}, textString="%name")}));
    end Duct;

    model HeatRecoveryUnit
      "Balanced ventilation with a constant-effectiveness heat recovery and constant-pressure fans (trano's system D);
       the reference of its air loop"
      parameter Integer nPorts_a = 1 "Number of extract connections";
      parameter Integer nPorts_b = 1 "Number of supply connections";
      parameter Real m_flow_nominal(unit="kg/s") "Nominal supply flow";
      parameter Real eps = 0.8 "Heat recovery effectiveness";
      parameter Real dpSup_nominal(unit="Pa") = 200 "Pressure rise of the supply fan";
      parameter Real dpRet_nominal(unit="Pa") = 200 "Pressure rise of the return fan";
      parameter Real etaFan = 0.5 "Overall efficiency of the fans";
      parameter Real m_flow_small(unit="kg/s") = 1e-6;
      parameter Real PSup(unit="W") = dpSup_nominal*m_flow_nominal/rhoAir/etaFan "Supply fan power at nominal flow";
      parameter Real PRet(unit="W") = dpRet_nominal*m_flow_nominal/rhoAir/etaFan "Return fan power at nominal flow";
      parameter Real dTFan(unit="K") = (PSup + eps*PRet)/(m_flow_nominal*cpAir)
        "Heating of the supply air by the fans (supply after the exchanger, return before it)";
      AirInlet port_a[nPorts_a] "Extract air"
        annotation (Placement(transformation(extent={{90,-70},{110,-50}})));
      AirOutlet port_b[nPorts_b] "Supply air"
        annotation (Placement(transformation(extent={{90,50},{110,70}})));
      Interfaces.RealInput y(unit="1") "Relative speed of the fans"
        annotation (Placement(transformation(extent={{-140,-20},{-100,20}})));
      Interfaces.WeatherBusIn weaBus "Weather: the outdoor air"
        annotation (Placement(transformation(extent={{-110,50},{-90,70}})));
      Real TExt(unit="K") "Mixed extract air temperature";
      Real TSup(unit="K") "Supply air temperature";
      Real PFan(unit="W") "Electrical power of the fans";
      Real EFan(unit="kWh", start=0, fixed=true) "Electricity meter of the fans";
    equation
      TExt = (sum(port_a[i].m_flow*port_a[i].T for i in 1:nPorts_a) + m_flow_small*sum(port_a[i].T for i in 1:nPorts_a)
        /nPorts_a)/(sum(port_a[i].m_flow for i in 1:nPorts_a) + m_flow_small);
      TSup = weaBus.TDryBul + eps*(TExt - weaBus.TDryBul) + dTFan;
      for i in 1:nPorts_b loop
        port_b[i].T = TSup;
        port_b[i].y = y;
      end for;
      PFan = y*(PSup + PRet);
      der(EFan) = PFan/3.6e6;
      annotation (Icon(coordinateSystem(preserveAspectRatio=false, extent={{-100,-100},{100,100}}), graphics={
          Rectangle(extent={{-100,65},{101,55}}, lineColor={0,0,255}, pattern=LinePattern.None,
            fillColor={0,0,255}, fillPattern=FillPattern.Solid),
          Rectangle(extent={{-100,-55},{101,-65}}, lineColor={0,0,255}, pattern=LinePattern.None,
            fillColor={0,127,0}, fillPattern=FillPattern.Solid),
          Rectangle(extent={{-70,78},{70,-80}}, lineColor={0,0,255}, pattern=LinePattern.None,
            fillColor={95,95,95}, fillPattern=FillPattern.Solid),
          Text(extent={{-56,-12},{54,-72}}, textColor={255,255,255}, textString="eps=%eps"),
          Text(extent={{-150,150},{150,110}}, textColor={0,0,255}, textString="%name")}));
    end HeatRecoveryUnit;
  end Ventilation;

  package Controls
    "Controllers of the closed-loop model: the controls of trano's Buildings models without events (smooth limits
     and set point changes, hysteresis as fast bistable states, anti-windup PI)"
    function smoothMaxN "Smooth maximum of a vector"
      input Real u[:];
      input Real delta = 1e-3;
      output Real y;
    algorithm
      y := u[1];
      for i in 2:size(u, 1) loop
        y := Utilities.smoothMax(y, u[i], delta);
      end for;
    end smoothMaxN;

    model Hysteresis
      "y goes to 1 when u rises above uHigh and back to 0 when u falls below uLow (CDL Hysteresis), as a bistable
       state switching within tau"
      parameter Real uLow "Threshold of the switch to 0";
      parameter Real uHigh "Threshold of the switch to 1";
      parameter Real tau(unit="s") = 10 "Switching time";
      parameter Real y_start = 0 "Initial output";
      Interfaces.RealInput u
        annotation (Placement(transformation(extent={{-140,-20},{-100,20}})));
      Real y(start=y_start, fixed=true);
    equation
      tau*der(y) = Utilities.regStep(u - (uHigh + (uLow - uHigh)*y), 1, 0, (uHigh - uLow)/10) - y;
      annotation (Icon(coordinateSystem(preserveAspectRatio=false, extent={{-100,-100},{100,100}}), graphics={
          Rectangle(extent={{-100,100},{100,-100}}, lineColor={0,0,0}, fillColor={210,210,210},
            fillPattern=FillPattern.Solid, borderPattern=BorderPattern.Raised),
          Polygon(points={{-80,90},{-88,68},{-72,68},{-80,90}}, lineColor={192,192,192}, fillColor={192,192,192},
            fillPattern=FillPattern.Solid),
          Line(points={{-80,68},{-80,-29}}, color={192,192,192}),
          Polygon(points={{92,-29},{70,-21},{70,-37},{92,-29}}, lineColor={192,192,192}, fillColor={192,192,192},
            fillPattern=FillPattern.Solid),
          Line(points={{-79,-29},{84,-29}}, color={192,192,192}),
          Line(points={{-79,-29},{41,-29}}),
          Line(points={{-15,-21},{1,-29},{-15,-36}}),
          Line(points={{41,51},{41,-29}}),
          Line(points={{33,3},{41,22},{50,3}}),
          Line(points={{-49,51},{81,51}}),
          Line(points={{-4,59},{-19,51},{-4,43}}),
          Line(points={{-59,29},{-49,11},{-39,29}}),
          Line(points={{-49,51},{-49,-29}}),
          Text(extent={{-92,-49},{-9,-92}}, textColor={192,192,192}, textString="%uLow"),
          Text(extent={{2,-49},{91,-92}}, textColor={192,192,192}, textString="%uHigh"),
          Text(extent={{-150,150},{150,110}}, textColor={0,0,255}, textString="%name")}));
    end Hysteresis;

    model PI
      "PI controller with limits and anti-windup (Modelica LimPID: back-calculation with Ni), its integral relaxed to
       the reset value while disabled"
      parameter Real k "Gain";
      parameter Real Ti(unit="s") "Integral time";
      parameter Real yMin = 0;
      parameter Real yMax = 1;
      parameter Real Ni = 0.9 "Anti-windup gain";
      parameter Real yReset = yMin "Output after a reset";
      parameter Real tauReset(unit="s") = 30 "Time constant of the reset while disabled";
      Interfaces.RealInput e "Control error"
        annotation (Placement(transformation(extent={{-140,-20},{-100,20}})));
      Interfaces.RealInput enable "1: integrate, 0: reset"
        annotation (Placement(transformation(extent={{-20,-20},{20,20}}, rotation=90, origin={0,-120})));
      Real I(start=yReset/k, fixed=true) "Integral of the error";
      Real yUnl "Unlimited output";
      Interfaces.RealOutput y
        annotation (Placement(transformation(extent={{100,-20},{140,20}})));
    equation
      yUnl = k*(e + I);
      y = Utilities.smoothLimit(yUnl, yMin, yMax, 1e-3*(yMax - yMin));
      der(I) = enable*(e/Ti + (y - yUnl)/(k*Ni*Ti)) + (1 - enable)*(yReset/k - e - I)/tauReset;
      annotation (Icon(coordinateSystem(preserveAspectRatio=false, extent={{-100,-100},{100,100}}), graphics={
          Rectangle(extent={{-100,-100},{100,100}}, lineColor={0,0,127}, fillColor={255,255,255},
            fillPattern=FillPattern.Solid),
          Polygon(points={{-80,82},{-88,60},{-72,60},{-80,82}}, lineColor={192,192,192}, fillColor={192,192,192},
            fillPattern=FillPattern.Solid),
          Line(points={{-80,68},{-80,-100}}, color={192,192,192}),
          Line(points={{-90,-80},{70,-80}}, color={192,192,192}),
          Polygon(points={{74,-80},{52,-72},{52,-88},{74,-80}}, lineColor={192,192,192}, fillColor={192,192,192},
            fillPattern=FillPattern.Solid),
          Line(points={{-80,-80},{-80,-22}}, color={0,0,0}),
          Line(points={{-80,-22},{6,56}}, color={0,0,0}),
          Line(points={{6,56},{68,56}}, color={0,0,0}),
          Text(extent={{-26,-22},{74,-62}}, textColor={0,0,0}, textString="PI"),
          Text(extent={{-150,150},{150,110}}, textColor={0,0,255}, textString="%name")}));
    end PI;

    partial model PartialEmissionControl
      "Emission control of a zone (trano EmissionControl): set point of its day schedule, output y to the valve or
       the ideal emitter"
      parameter Real schedule[:](each unit="s") = 3600*{7, 19} "Day schedule: occupied between pairs of instants";
      parameter Real THeaSet(unit="K") = 294.15 "Set point when occupied";
      parameter Real THeaSetBack(unit="K") = 289.15 "Set point otherwise";
      parameter Real k = 1 "Gain";
      Interfaces.RealInput TZon(unit="K") "Zone air temperature"
        annotation (Placement(transformation(extent={{-140,-20},{-100,20}})));
      Interfaces.RealOutput y(unit="1") "Valve opening, or share of the power of an ideal emitter"
        annotation (Placement(transformation(extent={{100,-20},{140,20}})));
      Real TSet(unit="K") "Set point";
    equation
      TSet = THeaSetBack + (THeaSet - THeaSetBack)*Utilities.occupancy(Utilities.timeOfDay(time), schedule);
      annotation (Icon(coordinateSystem(preserveAspectRatio=false, extent={{-100,-100},{100,100}}), graphics={
          Rectangle(extent={{-100,-100},{100,100}}, lineColor={0,0,127}, fillColor={255,255,255},
            fillPattern=FillPattern.Solid),
          Text(extent={{-150,150},{150,110}}, textColor={0,0,255}, textString="%name")}));
    end PartialEmissionControl;

    model EmissionP "Variant PController: P controller (IDEAS LimPID) between 0 and 1"
      extends PartialEmissionControl(k=5);
    equation
      y = Utilities.smoothLimit(k*(TSet - TZon), 0, 1, 1e-3);
      annotation (Icon(coordinateSystem(preserveAspectRatio=false, extent={{-100,-100},{100,100}}), graphics={
          Text(extent={{-90,40},{90,-40}}, textColor={0,0,0}, textString="P")}));
    end EmissionP;

    model EmissionPI "Variant default: PI heating loop of Buildings G36 ControlLoops (k = 0.1, Ti = 900 s)"
      extends PartialEmissionControl;
      parameter Real kHea = 0.1 "Gain of the heating loop";
      parameter Real TiHea(unit="s") = 900 "Integral time of the heating loop";
      PI conHea(k=kHea, Ti=TiHea, e=TSet - TZon, enable=1);
    equation
      y = conHea.y;
      annotation (Icon(coordinateSystem(preserveAspectRatio=false, extent={{-100,-100},{100,100}}), graphics={
          Text(extent={{-90,40},{90,-40}}, textColor={0,0,0}, textString="PI")}));
    end EmissionPI;

    model EmissionOnOff "Variant onoff: on below the set point minus half the band, off above it plus half the band"
      extends PartialEmissionControl;
      parameter Real bandwidth(unit="K") = 0.1 "Band of the on/off controller (Modelica OnOffController)";
      Hysteresis onOff(uLow=-bandwidth/2, uHigh=bandwidth/2, u=TSet - TZon);
    equation
      y = onOff.y;
      annotation (Icon(coordinateSystem(preserveAspectRatio=false, extent={{-100,-100},{100,100}}), graphics={
          Text(extent={{-90,40},{90,-40}}, textColor={0,0,0}, textString="on/off")}));
    end EmissionOnOff;

    model EmissionMonitored
      "Variant MonitoredSetpoint: P controller (IDEAS LimPID) between 0 and 1 towards a set point read from external
       data"
      parameter Real k = 1 "Gain";
      Interfaces.RealInput TSet(unit="K") "Set point"
        annotation (Placement(transformation(extent={{-140,40},{-100,80}})));
      Interfaces.RealInput TZon(unit="K") "Zone air temperature"
        annotation (Placement(transformation(extent={{-140,-80},{-100,-40}})));
      Interfaces.RealOutput y(unit="1") "Valve opening, or share of the power of an ideal emitter"
        annotation (Placement(transformation(extent={{100,-20},{140,20}})));
    equation
      y = Utilities.smoothLimit(k*(TSet - TZon), 0, 1, 1e-3);
      annotation (Icon(coordinateSystem(preserveAspectRatio=false, extent={{-100,-100},{100,100}}), graphics={
          Rectangle(extent={{-100,-100},{100,100}}, lineColor={0,0,127}, fillColor={255,255,255},
            fillPattern=FillPattern.Solid),
          Text(extent={{-90,40},{90,-40}}, textColor={0,0,0}, textString="P"),
          Text(extent={{-150,150},{150,110}}, textColor={0,0,255}, textString="%name")}));
    end EmissionMonitored;

    model CollectorControl
      "Collector control of a pump (trano CollectorControl): on when a valve opens beyond 0.5, off when all are
       below 0.01, the speed from a P controller holding the head at dp_nominal"
      parameter Integer nVal = 1 "Number of valves";
      parameter Real k = 1 "Gain";
      Interfaces.RealInput yVal[nVal] "Openings of the valves of the circuit"
        annotation (Placement(transformation(extent={{-140,40},{-100,80}})));
      Interfaces.RealInput dpRel "Head of the pump relative to its nominal head"
        annotation (Placement(transformation(extent={{-140,-80},{-100,-40}})));
      Interfaces.RealOutput yMax "Largest opening (the boiler control reads it)"
        annotation (Placement(transformation(extent={{100,40},{140,80}})));
      Hysteresis hysPum(uLow=0.01, uHigh=0.5, u=yMax);
      Interfaces.RealOutput y(unit="1") "Speed of the pump"
        annotation (Placement(transformation(extent={{100,-20},{140,20}})));
    equation
      yMax = smoothMaxN(yVal);
      y = Utilities.smoothLimit(k*(hysPum.y - dpRel), 0, 1, 1e-3);
      annotation (Icon(coordinateSystem(preserveAspectRatio=false, extent={{-100,-100},{100,100}}), graphics={
          Rectangle(extent={{-100,-100},{100,100}}, lineColor={0,0,127}, fillColor={255,255,255},
            fillPattern=FillPattern.Solid),
          Text(extent={{-90,40},{90,-40}}, textColor={0,0,0}, textString="collector"),
          Text(extent={{-150,150},{150,110}}, textColor={0,0,255}, textString="%name")}));
    end CollectorControl;

    model ThreeWayValveControl
      "Three-way valve control (trano ThreeWayValveControl): P controller on the supply temperature measured
       downstream (filtered by tauSen)"
      parameter Real TColSet(unit="K") = 363.15 "Supply temperature set point";
      parameter Real k = 1 "Gain";
      parameter Real tauSen(unit="s") = 10 "Time constant of the temperature measurement";
      Interfaces.RealInput u(unit="K") "Measured supply temperature"
        annotation (Placement(transformation(extent={{-140,-20},{-100,20}})));
      Interfaces.RealOutput y(unit="1") "Opening of the supply path"
        annotation (Placement(transformation(extent={{100,-20},{140,20}})));
      Real TMea(unit="K", start=TColSet - 30, fixed=true) "Filtered measurement";
    equation
      tauSen*der(TMea) = u - TMea;
      y = Utilities.smoothLimit(k*(TColSet - TMea), 0, 1, 1e-3);
      annotation (Icon(coordinateSystem(preserveAspectRatio=false, extent={{-100,-100},{100,100}}), graphics={
          Rectangle(extent={{-100,-100},{100,100}}, lineColor={0,0,127}, fillColor={255,255,255},
            fillPattern=FillPattern.Solid),
          Text(extent={{-90,40},{90,-40}}, textColor={0,0,0}, textString="3WV"),
          Text(extent={{-150,150},{150,110}}, textColor={0,0,255}, textString="%name")}));
    end ThreeWayValveControl;

    model BoilerDemand
      "Demand of a production (trano BoilerControl, variant simple): on when a valve of its circuits opens beyond 0.5,
       off when all are below 0.01"
      parameter Integer n = 1 "Number of circuits";
      Interfaces.RealInput yMax[n] "Largest opening of the valves of each circuit"
        annotation (Placement(transformation(extent={{-140,-20},{-100,20}})));
      Hysteresis hys(uLow=0.01, uHigh=0.5, u=smoothMaxN(yMax));
      Interfaces.RealOutput y(unit="1") "Demand"
        annotation (Placement(transformation(extent={{100,-20},{140,20}})));
    equation
      y = hys.y;
      annotation (Icon(coordinateSystem(preserveAspectRatio=false, extent={{-100,-100},{100,100}}), graphics={
          Rectangle(extent={{-100,-100},{100,100}}, lineColor={0,0,127}, fillColor={255,255,255},
            fillPattern=FillPattern.Solid),
          Text(extent={{-90,40},{90,-40}}, textColor={0,0,0}, textString="demand"),
          Text(extent={{-150,150},{150,110}}, textColor={0,0,255}, textString="%name")}));
    end BoilerDemand;

    model BoilerTemperatureControl
      "Firing of a boiler without storage (trano Buildings boiler): P controller (k) on the boiler temperature, while
       there is demand"
      parameter Real TempSet(unit="K") = 353.15 "Boiler temperature set point";
      parameter Real k = 1 "Gain";
      Interfaces.RealInput T(unit="K") "Boiler water temperature"
        annotation (Placement(transformation(extent={{-140,40},{-100,80}})));
      Interfaces.RealInput demand "Demand, 0 or 1"
        annotation (Placement(transformation(extent={{-140,-80},{-100,-40}})));
      Interfaces.RealOutput y(unit="1") "Part load ratio"
        annotation (Placement(transformation(extent={{100,-20},{140,20}})));
    equation
      y = demand*Utilities.smoothLimit(k*(TempSet - T), 0, 1, 1e-3);
      annotation (Icon(coordinateSystem(preserveAspectRatio=false, extent={{-100,-100},{100,100}}), graphics={
          Rectangle(extent={{-100,-100},{100,100}}, lineColor={0,0,127}, fillColor={255,255,255},
            fillPattern=FillPattern.Solid),
          Text(extent={{-90,40},{90,-40}}, textColor={0,0,0}, textString="boiler"),
          Text(extent={{-150,150},{150,110}}, textColor={0,0,255}, textString="%name")}));
    end BoilerTemperatureControl;

    model HeatPumpControl
      "Control of trano's air-to-water heat pump (Buildings model): heating curve, heating season, buffer charged
       between TSupSet - dTHys/2 and TSupSet + dTHys/2, compressor PI on the condenser outlet towards TSupSet + dTHys
       (minimum speed yComMin); the minimum on and off times of the safety control are not modelled"
      parameter Real TSet(unit="K") = 323.15 "Supply temperature at the design outdoor temperature";
      parameter Real TSupMin(unit="K") = 303.15 "Supply temperature at the heating limit";
      parameter Real TOutDes(unit="K") = 265.15 "Design outdoor temperature";
      parameter Real TOutHeaLim(unit="K") = 289.15 "Heating limit";
      parameter Real dTHys(unit="K") = 5 "Band of the buffer charging";
      parameter Real kCom = 0.1 "Gain of the compressor controller";
      parameter Real TiCom(unit="s") = 300 "Integral time of the compressor controller";
      parameter Real yComMin = 0.3 "Minimum compressor speed";
      parameter Real tauSen(unit="s") = 30 "Time constant of the condenser outlet temperature";
      Interfaces.RealInput demand "Demand of the circuits, 0 or 1"
        annotation (Placement(transformation(extent={{-140,50},{-100,90}})));
      Interfaces.RealInput TOut(unit="K") "Outdoor air temperature"
        annotation (Placement(transformation(extent={{-140,5},{-100,45}})));
      Interfaces.RealInput TBuf(unit="K") "Buffer temperature"
        annotation (Placement(transformation(extent={{-140,-45},{-100,-5}})));
      Interfaces.RealInput TConOut(unit="K") "Condenser outlet temperature"
        annotation (Placement(transformation(extent={{-140,-90},{-100,-50}})));
      Interfaces.RealOutput y(unit="1") "Compressor speed"
        annotation (Placement(transformation(extent={{100,-20},{140,20}})));
      Real TSupSet(unit="K") "Supply temperature set point (heating curve)";
      Real TCon(unit="K", start=TSet, fixed=true) "Measured condenser outlet temperature";
      Real heaOn "Heating on";
      Hysteresis warOut(uLow=TOutHeaLim - 1, uHigh=TOutHeaLim + 1, u=TOut) "Outside the heating season";
      Hysteresis bufCha(uLow=-dTHys/2, uHigh=dTHys/2, u=TSupSet - TBuf, y_start=1) "Charging the buffer";
      PI conCom(k=kCom, Ti=TiCom, yMin=yComMin, yMax=1, yReset=yComMin, e=TSupSet + dTHys - TCon, enable=heaOn);
    equation
      TSupSet = Utilities.smoothMin(TSet, Utilities.smoothMax(TSupMin, TSet + (TSupMin - TSet)*(TOut - TOutDes)
        /(TOutHeaLim - TOutDes), 0.1), 0.1);
      tauSen*der(TCon) = TConOut - TCon;
      heaOn = demand*(1 - warOut.y)*bufCha.y;
      y = heaOn*conCom.y;
      annotation (Icon(coordinateSystem(preserveAspectRatio=false, extent={{-100,-100},{100,100}}), graphics={
          Rectangle(extent={{-100,-100},{100,100}}, lineColor={0,0,127}, fillColor={255,255,255},
            fillPattern=FillPattern.Solid),
          Text(extent={{-90,40},{90,-40}}, textColor={0,0,0}, textString="heat pump"),
          Text(extent={{-150,150},{150,110}}, textColor={0,0,255}, textString="%name")}));
    end HeatPumpControl;
  end Controls;

  package Electrical "Electricity production"
    model Photovoltaic "PV array (Buildings PVSimpleOriented): P = A*fAct*eta*eta_DCAC*(HDir + HDif)"
      parameter Real A(unit="m2") "Area of the modules";
      parameter Real eta = 0.12 "Module conversion efficiency";
      parameter Real fAct = 0.9 "Fraction of the area with active cells";
      parameter Real eta_DCAC = 0.9 "Efficiency of the conversion from DC to AC";
      parameter Real til(unit="rad") "Tilt";
      parameter Real azi(unit="rad") "Azimuth: 0 south";
      Interfaces.WeatherBusIn weaBus "Weather"
        annotation (Placement(transformation(extent={{-10,90},{10,110}})));
      BoundaryConditions.TiltedSurface sol(final azi=azi, final til=til) "Irradiance on the modules";
      Real P(unit="W") "Electrical power produced";
      Real EPro(unit="kWh", start=0, fixed=true) "Production meter";
    equation
      connect(weaBus, sol.weaBus);
      P = A*fAct*eta*eta_DCAC*(sol.HDir + sol.HDif);
      der(EPro) = P/3.6e6;
      annotation (Icon(coordinateSystem(preserveAspectRatio=false, extent={{-100,-100},{100,100}}), graphics={
          Polygon(points={{-80,-52},{-32,63},{78,63},{29,-52},{-80,-52}}, fillColor={205,203,203},
            fillPattern=FillPattern.Solid, pattern=LinePattern.None, lineColor={0,0,0}),
          Polygon(points={{-69,-45},{-57,-19},{-34,-19},{-45,-45},{-69,-45}}, fillColor={6,13,150},
            fillPattern=FillPattern.Solid, pattern=LinePattern.None),
          Polygon(points={{-53,-9},{-41,17},{-18,17},{-29,-9},{-53,-9}}, fillColor={6,13,150},
            fillPattern=FillPattern.Solid, pattern=LinePattern.None),
          Polygon(points={{-38,27},{-26,53},{-3,53},{-14,27},{-38,27}}, fillColor={6,13,150},
            fillPattern=FillPattern.Solid, pattern=LinePattern.None),
          Polygon(points={{-36,-45},{-24,-19},{-1,-19},{-12,-45},{-36,-45}}, fillColor={6,13,150},
            fillPattern=FillPattern.Solid, pattern=LinePattern.None),
          Polygon(points={{-20,-9},{-8,17},{15,17},{4,-9},{-20,-9}}, fillColor={6,13,150},
            fillPattern=FillPattern.Solid, pattern=LinePattern.None),
          Polygon(points={{-5,27},{7,53},{30,53},{19,27},{-5,27}}, fillColor={6,13,150},
            fillPattern=FillPattern.Solid, pattern=LinePattern.None),
          Polygon(points={{-3,-45},{9,-19},{32,-19},{21,-45},{-3,-45}}, fillColor={6,13,150},
            fillPattern=FillPattern.Solid, pattern=LinePattern.None),
          Polygon(points={{13,-9},{25,17},{48,17},{37,-9},{13,-9}}, fillColor={6,13,150},
            fillPattern=FillPattern.Solid, pattern=LinePattern.None),
          Polygon(points={{28,27},{40,53},{63,53},{52,27},{28,27}}, fillColor={6,13,150},
            fillPattern=FillPattern.Solid, pattern=LinePattern.None),
          Text(extent={{-150,-104},{150,-64}}, textColor={0,0,0}, textString="%name")}));
    end Photovoltaic;
  end Electrical;

  package HVAC "Ideal heating and cooling"
    model IdealHeatingCooling "Heat flow rate Q_flow (an input), split between the room air and its radiant star"
      parameter Real fraRad = 0 "Radiant share";
      Interfaces.RealInput Q_flow(unit="W") "Heat flow rate, positive for heating"
        annotation (Placement(transformation(extent={{-140,-20},{-100,20}})));
      Interfaces.HeatPort heatPortCon "Convective heat to the room air"
        annotation (Placement(transformation(extent={{90,30},{110,50}})));
      Interfaces.HeatPort heatPortRad "Radiative heat to the room surfaces"
        annotation (Placement(transformation(extent={{90,-50},{110,-30}})));
    equation
      heatPortCon.Q_flow = -(1 - fraRad)*Q_flow;
      heatPortRad.Q_flow = -fraRad*Q_flow;
      annotation (Icon(coordinateSystem(preserveAspectRatio=false, extent={{-100,-100},{100,100}}), graphics={
          Line(points={{-60,-20},{40,-20}}, color={191,0,0}, thickness=0.5),
          Line(points={{-60,20},{40,20}}, color={191,0,0}, thickness=0.5),
          Line(points={{-80,0},{-60,-20}}, color={191,0,0}, thickness=0.5),
          Line(points={{-80,0},{-60,20}}, color={191,0,0}, thickness=0.5),
          Polygon(points={{40,0},{40,40},{70,20},{40,0}}, lineColor={191,0,0}, fillColor={191,0,0},
            fillPattern=FillPattern.Solid),
          Polygon(points={{40,-40},{40,0},{70,-20},{40,-40}}, lineColor={191,0,0}, fillColor={191,0,0},
            fillPattern=FillPattern.Solid),
          Rectangle(extent={{70,40},{90,-40}}, lineColor={191,0,0}, fillColor={191,0,0},
            fillPattern=FillPattern.Solid),
          Text(extent={{-150,150},{150,110}}, textColor={0,0,255}, textString="%name")}));
    end IdealHeatingCooling;

    model IdealHeater
      "Ideal emitter (trano radiator variants ideal and idealbus): Q_flow_nominal times the control y, split between
       the room air and its radiant star"
      parameter Real Q_flow_nominal(unit="W") "Nominal power";
      parameter Real fraRad = 0 "Radiant share";
      Interfaces.RealInput y(unit="1") "Share of the nominal power"
        annotation (Placement(transformation(extent={{-140,-20},{-100,20}})));
      Interfaces.HeatPort heatPortCon "Convective heat to the room air"
        annotation (Placement(transformation(extent={{90,30},{110,50}})));
      Interfaces.HeatPort heatPortRad "Radiative heat to the room surfaces"
        annotation (Placement(transformation(extent={{90,-50},{110,-30}})));
      Real Q_flow(unit="W") "Heat flow rate";
    equation
      Q_flow = Q_flow_nominal*Utilities.smoothLimit(y, 0, 1, 1e-3);
      heatPortCon.Q_flow = -(1 - fraRad)*Q_flow;
      heatPortRad.Q_flow = -fraRad*Q_flow;
      annotation (Icon(coordinateSystem(preserveAspectRatio=false, extent={{-100,-100},{100,100}}), graphics={
          Line(points={{-60,-20},{40,-20}}, color={191,0,0}, thickness=0.5),
          Line(points={{-60,20},{40,20}}, color={191,0,0}, thickness=0.5),
          Line(points={{-80,0},{-60,-20}}, color={191,0,0}, thickness=0.5),
          Line(points={{-80,0},{-60,20}}, color={191,0,0}, thickness=0.5),
          Polygon(points={{40,0},{40,40},{70,20},{40,0}}, lineColor={191,0,0}, fillColor={191,0,0},
            fillPattern=FillPattern.Solid),
          Polygon(points={{40,-40},{40,0},{70,-20},{40,-40}}, lineColor={191,0,0}, fillColor={191,0,0},
            fillPattern=FillPattern.Solid),
          Rectangle(extent={{70,40},{90,-40}}, lineColor={191,0,0}, fillColor={191,0,0},
            fillPattern=FillPattern.Solid),
          Text(extent={{-150,150},{150,110}}, textColor={0,0,255}, textString="%name")}));
    end IdealHeater;

    model IdealHeatingCoolingPI
      "Ideal heating and cooling of a zone towards day schedules of set points (trano IdealHeatingCooling): a PI
       controller per mode, limited by the capacities"
      parameter Real TSetHea[:, 2] = [0, 293.15] "Heating set point: time of day [s] and set point [K]";
      parameter Real TSetCoo[:, 2] = [0, 300.15] "Cooling set point: time of day [s] and set point [K]";
      parameter Real QHea_flow_max(unit="W") = 1e6 "Heating capacity";
      parameter Real QCoo_flow_max(unit="W") = 1e6 "Cooling capacity";
      parameter Real k = 0.1 "Gain [1/K]";
      parameter Real Ti(unit="s") = 300 "Integral time";
      parameter Real frad = 0 "Radiant share";
      Interfaces.HeatPort heatPortCon "Convective heat to the room air"
        annotation (Placement(transformation(extent={{90,30},{110,50}})));
      Interfaces.HeatPort heatPortRad "Radiative heat to the room surfaces"
        annotation (Placement(transformation(extent={{90,-50},{110,-30}})));
      Real QHea_flow(unit="W") "Heating";
      Real QCoo_flow(unit="W") "Cooling, positive when cooling";
      Real EHea(unit="kWh", start=0, fixed=true) "Heating meter";
      Real ECoo(unit="kWh", start=0, fixed=true) "Cooling meter";
      Controls.PI conHea(k=k, Ti=Ti, e=Utilities.dayTable(Utilities.timeOfDay(time), TSetHea) - heatPortCon.T, enable=1);
      Controls.PI conCoo(k=k, Ti=Ti, e=heatPortCon.T - Utilities.dayTable(Utilities.timeOfDay(time), TSetCoo), enable=1);
    equation
      QHea_flow = conHea.y*QHea_flow_max;
      QCoo_flow = conCoo.y*QCoo_flow_max;
      der(EHea) = QHea_flow/3.6e6;
      der(ECoo) = QCoo_flow/3.6e6;
      heatPortCon.Q_flow = -(1 - frad)*(QHea_flow - QCoo_flow);
      heatPortRad.Q_flow = -frad*(QHea_flow - QCoo_flow);
      annotation (Icon(coordinateSystem(preserveAspectRatio=false, extent={{-100,-100},{100,100}}), graphics={
          Line(points={{-60,-20},{40,-20}}, color={191,0,0}, thickness=0.5),
          Line(points={{-60,20},{40,20}}, color={191,0,0}, thickness=0.5),
          Line(points={{-80,0},{-60,-20}}, color={191,0,0}, thickness=0.5),
          Line(points={{-80,0},{-60,20}}, color={191,0,0}, thickness=0.5),
          Polygon(points={{40,0},{40,40},{70,20},{40,0}}, lineColor={191,0,0}, fillColor={191,0,0},
            fillPattern=FillPattern.Solid),
          Polygon(points={{40,-40},{40,0},{70,-20},{40,-40}}, lineColor={191,0,0}, fillColor={191,0,0},
            fillPattern=FillPattern.Solid),
          Rectangle(extent={{70,40},{90,-40}}, lineColor={191,0,0}, fillColor={191,0,0},
            fillPattern=FillPattern.Solid),
          Text(extent={{-150,150},{150,110}}, textColor={0,0,255}, textString="%name"),
          Text(extent={{-80,80},{20,40}}, textColor={0,0,0}, textString="PI")}));
    end IdealHeatingCoolingPI;
  end HVAC;
end FastModel;


package Data "Constructions and glazings of the building"
  package Constructions "Opaque constructions, layers from the outside"
    record cavity_wall_001 = house_infiltration_air_water_heat_pump.FastModel.Data.Construction(
    nLay=6,
    x={0.18, 0.09, 0.02, 0.05, 0.14, 0.01},
    k={0.036, 0.3, 0.118, 0.036, 0.6, 0.25},
    c={840.0, 880.0, 1006.0, 840.0, 840.0, 1000.0},
    d={80.0, 850.0, 1.2, 80.0, 975.0, 900.0},
    absIR_a=0.85,
    absIR_b=0.85,
    absSol_a=0.65,
    absSol_b=0.65) "cavity_wall_001";
    record floor_001 = house_infiltration_air_water_heat_pump.FastModel.Data.Construction(
    nLay=4,
    x={0.2, 0.04, 0.05, 0.1},
    k={1.4, 0.036, 0.6, 0.11},
    c={840.0, 1470.0, 840.0, 1880.0},
    d={2100.0, 26.0, 1100.0, 550.0},
    absIR_a=0.85,
    absIR_b=0.85,
    absSol_a=0.65,
    absSol_b=0.65) "floor_001";
    record innerwall_001 = house_infiltration_air_water_heat_pump.FastModel.Data.Construction(
    nLay=3,
    x={0.02, 0.14, 0.02},
    k={0.5, 0.54, 0.5},
    c={1000.0, 840.0, 1000.0},
    d={1300.0, 1400.0, 1300.0},
    absIR_a=0.85,
    absIR_b=0.85,
    absSol_a=0.65,
    absSol_b=0.65) "innerwall_001";
    record roof_001 = house_infiltration_air_water_heat_pump.FastModel.Data.Construction(
    nLay=3,
    x={0.025, 0.2, 0.02},
    k={1.4, 0.036, 0.5},
    c={840.0, 840.0, 1000.0},
    d={2100.0, 80.0, 1300.0},
    absIR_a=0.85,
    absIR_b=0.85,
    absSol_a=0.65,
    absSol_b=0.65) "roof_001";
  end Constructions;

  package Glazing "Glazings, panes from the outside"
    record simple_001 = house_infiltration_air_water_heat_pump.FastModel.Data.Glazing(
    nPan=2,
    x={0.003, 0.003},
    d={2500.0, 2500.0},
    c={840.0, 840.0},
    RPan={0.003, 0.003},
    RGap={0.1877970851},
    tau={0.3620364551, 0.3602843178, 0.3548441495, 0.3450413818, 0.3292491647, 0.3037865332, 0.2607847706, 0.1864602554, 0.07422317154, 0, 0.2766700621},
    absPan={{0.339707731, 0.3412568993, 0.3458636541, 0.3533802372, 0.3634622278, 0.3753342232, 0.3869545994, 0.3908491099, 0.3502546765, 0, 0.3755567822}, {0.1961030798, 0.1965488107, 0.1977545322, 0.1992495931, 0.1999435273, 0.1974565349, 0.1867032328, 0.1575537563, 0.09391933875, 0, 0.1866426998}},
    absIR_a=0.84,
    absIR_b=0.84,
    UFra=1.4) "simple_001";
  end Glazing;
end Data;

package Components
  package Containers "Containers of building_mpc"
    model distribution


extends Trano.BaseClasses.Containers.distribution;
package MediumW = Modelica.Media.Water.ConstantPropertyLiquidWater;

replaceable package Medium = Modelica.Media.Interfaces.PartialMedium;

// Define Fluid Ports
FastModel.Interfaces.WaterInlet port_a
    annotation (
Placement(transformation(extent= {{88,40},{108,60}} ), iconTransformation(
      extent= {{88,40},{108,60}} )),
iconTransformation(extent=  {{90,-60},{110,-40}} ));

FastModel.Interfaces.WaterOutlet port_b
annotation (
Placement(transformation(extent= {{90,-60},{110,-40}} ), iconTransformation(
      extent= {{90,-60},{110,-40}} )),
iconTransformation(extent=  {{90,40},{110,60}} ));

FastModel.Interfaces.WaterInlet[6] port_a1
    annotation (
        Placement(transformation(extent= {{-110,-58},{-90,-38}} )),
        iconTransformation(extent= {{-110,-58},{-90,-38}} )
    );

FastModel.Interfaces.WaterOutlet[6] port_b1
    annotation (
        Placement(transformation(extent= {{-110,40},{-90,60}} )),
        iconTransformation(extent= {{-110,38},{-90,58}} )
    );

// Data Bus Connection
Trano.Controls.BaseClasses.DataBus dataBus 
    annotation (
        Placement(transformation(extent= {{-118,68},{-78,108}} )), 
        iconTransformation(extent= {{-228,58},{-208,78}} )
    );
    FastModel.Hydronics.Junction split_valve_002(    pressureDriven=true,
    dp_nominal={5000,-1,-1},
    m_flow_nominal=0.15*{1,-1,-1},    nPorts_1=6) annotation (
    Placement(transformation(origin = { -54.277740478515625, -85.86614227294922 },
    extent = {{ 5, -5}, {-5, 5}}
)));
    FastModel.Hydronics.Pump pump_001(
    nPorts_a=1,
    nPorts_b=1,
    dp_nominal=30000.0,
    m_flow_nominal=0.12,    pressureDriven=true,
    y=control_1.y) annotation (
    Placement(transformation(origin = { -60.41844177246094, -23.12232208251953 },
    extent = {{ 5, -5}, {-5, 5}}
)));
    house_infiltration_air_water_heat_pump.Components.BaseClasses.CollectorControlControl_1 control_1(
    nVal=6,
    k=1.0,
    dpRel=pump_001.dp/pump_001.dp_nominal) annotation (
    Placement(transformation(origin = { 83.21334838867188, -100.0 },
    extent = {{ 5, -5}, {-5, 5}}
)));
    FastModel.Hydronics.ThreeWayValve three_way_valve_001(
    pressureDriven=true,
    m_flow_nominal=0.12,
    dpValve_nominal=6000.0,
    dpFixed_nominal={2000,0},
    fraK=0.7,
    R=50.0,
    l={0.01,0.01},
    delta0=0.01) annotation (
    Placement(transformation(origin = { -87.55238342285156, 72.57684326171875 },
    extent = {{ 5, -5}, {-5, 5}}
)));
    FastModel.Controls.ThreeWayValveControl control_2(
    TColSet=363.15,
    k=1.0) annotation (
    Placement(transformation(origin = { 100.0, 100.0 },
    extent = {{ 5, -5}, {-5, 5}}
)));
    FastModel.Hydronics.TemperatureSensor temperature_sensor_001(    pressureDriven=true,    m_flow_nominal=0.15,    nPorts_a=1,
    nPorts_b=6) annotation (
    Placement(transformation(origin = { -100.0, 32.13200378417969 },
    extent = {{ 5, -5}, {-5, 5}}
)));
equation        
        connect(split_valve_002.port_1[1],port_a1[1])
        annotation (Line(
        points={{ -54.277740478515625, -85.86614227294922 }    ,{ -27.138870239257812, -85.86614227294922 }    ,{ -27.138870239257812, 0.0 }    ,{ 0.0, 0.0 }    },
        color={0, 0, 139},
        thickness=0.1,pattern =
        LinePattern.Dash,
        smooth=Smooth.None))
            ;        
        connect(split_valve_002.port_1[2],port_a1[2])
        annotation (Line(
        points={{ -54.277740478515625, -85.86614227294922 }    ,{ -27.138870239257812, -85.86614227294922 }    ,{ -27.138870239257812, 0.0 }    ,{ 0.0, 0.0 }    },
        color={0, 0, 139},
        thickness=0.1,pattern =
        LinePattern.Dash,
        smooth=Smooth.None))
            ;        
        connect(split_valve_002.port_1[3],port_a1[3])
        annotation (Line(
        points={{ -54.277740478515625, -85.86614227294922 }    ,{ -27.138870239257812, -85.86614227294922 }    ,{ -27.138870239257812, 0.0 }    ,{ 0.0, 0.0 }    },
        color={0, 0, 139},
        thickness=0.1,pattern =
        LinePattern.Dash,
        smooth=Smooth.None))
            ;        
        connect(split_valve_002.port_1[4],port_a1[4])
        annotation (Line(
        points={{ -54.277740478515625, -85.86614227294922 }    ,{ -27.138870239257812, -85.86614227294922 }    ,{ -27.138870239257812, 0.0 }    ,{ 0.0, 0.0 }    },
        color={0, 0, 139},
        thickness=0.1,pattern =
        LinePattern.Dash,
        smooth=Smooth.None))
            ;        
        connect(split_valve_002.port_1[5],port_a1[5])
        annotation (Line(
        points={{ -54.277740478515625, -85.86614227294922 }    ,{ -27.138870239257812, -85.86614227294922 }    ,{ -27.138870239257812, 0.0 }    ,{ 0.0, 0.0 }    },
        color={0, 0, 139},
        thickness=0.1,pattern =
        LinePattern.Dash,
        smooth=Smooth.None))
            ;        
        connect(split_valve_002.port_1[6],port_a1[6])
        annotation (Line(
        points={{ -54.277740478515625, -85.86614227294922 }    ,{ -27.138870239257812, -85.86614227294922 }    ,{ -27.138870239257812, 0.0 }    ,{ 0.0, 0.0 }    },
        color={0, 0, 139},
        thickness=0.1,pattern =
        LinePattern.Dash,
        smooth=Smooth.None))
            ;        
        connect(split_valve_002.port_2[1],port_b)
        annotation (Line(
        points={{ -54.277740478515625, -85.86614227294922 }    ,{ -27.138870239257812, -85.86614227294922 }    ,{ -27.138870239257812, 0.0 }    ,{ 0.0, 0.0 }    },
        color={0, 0, 139},
        thickness=0.1,pattern =
        LinePattern.Dash,
        smooth=Smooth.None))
            ;        
        connect(split_valve_002.port_3[1],three_way_valve_001.port_3[1])
        annotation (Line(
        points={{ -54.277740478515625, -85.86614227294922 }    ,{ -70.9150619506836, -85.86614227294922 }    ,{ -70.9150619506836, 72.57684326171875 }    ,{ -87.55238342285156, 72.57684326171875 }    },
        color={255,204,51},
        thickness=0.1,pattern =
        LinePattern.Solid,
        smooth=Smooth.None))
            ;        
        connect(pump_001.port_a[1],port_a)
        annotation (Line(
        points={{ -60.41844177246094, -23.12232208251953 }    ,{ -30.20922088623047, -23.12232208251953 }    ,{ -30.20922088623047, 0.0 }    ,{ 0.0, 0.0 }    },
        color={0, 0, 139},
        thickness=0.1,pattern =
        LinePattern.Dash,
        smooth=Smooth.None))
            ;        
        connect(pump_001.port_b[1],three_way_valve_001.port_1[1])
        annotation (Line(
        points={{ -60.41844177246094, -23.12232208251953 }    ,{ -73.98541259765625, -23.12232208251953 }    ,{ -73.98541259765625, 72.57684326171875 }    ,{ -87.55238342285156, 72.57684326171875 }    },
        color={255,204,51},
        thickness=0.1,pattern =
        LinePattern.Solid,
        smooth=Smooth.None))
            ;        
        connect(three_way_valve_001.y,control_2.y)
        annotation (Line(
        points={{ -87.55238342285156, 72.57684326171875 }    ,{ 6.223808288574219, 72.57684326171875 }    ,{ 6.223808288574219, 100.0 }    ,{ 100.0, 100.0 }    },
        color={255,204,51},
        thickness=0.1,pattern =
        LinePattern.Solid,
        smooth=Smooth.None))
            ;        
        connect(three_way_valve_001.port_2[1],temperature_sensor_001.port_a[1])
        annotation (Line(
        points={{ -87.55238342285156, 72.57684326171875 }    ,{ -93.77619171142578, 72.57684326171875 }    ,{ -93.77619171142578, 32.13200378417969 }    ,{ -100.0, 32.13200378417969 }    },
        color={255,204,51},
        thickness=0.1,pattern =
        LinePattern.Solid,
        smooth=Smooth.None))
            ;        
        connect(control_2.u,temperature_sensor_001.T)
        annotation (Line(
        points={{ 100.0, 100.0 }    ,{ 0.0, 100.0 }    ,{ 0.0, 32.13200378417969 }    ,{ -100.0, 32.13200378417969 }    },
        color={255,204,51},
        thickness=0.1,pattern =
        LinePattern.Solid,
        smooth=Smooth.None))
            ;        
        connect(temperature_sensor_001.port_b[1],port_b1[1])
        annotation (Line(
        points={{ -100.0, 32.13200378417969 }    ,{ -50.0, 32.13200378417969 }    ,{ -50.0, 0.0 }    ,{ 0.0, 0.0 }    },
        color={0, 0, 139},
        thickness=0.1,pattern =
        LinePattern.Dash,
        smooth=Smooth.None))
            ;        
        connect(temperature_sensor_001.port_b[2],port_b1[2])
        annotation (Line(
        points={{ -100.0, 32.13200378417969 }    ,{ -50.0, 32.13200378417969 }    ,{ -50.0, 0.0 }    ,{ 0.0, 0.0 }    },
        color={0, 0, 139},
        thickness=0.1,pattern =
        LinePattern.Dash,
        smooth=Smooth.None))
            ;        
        connect(temperature_sensor_001.port_b[3],port_b1[3])
        annotation (Line(
        points={{ -100.0, 32.13200378417969 }    ,{ -50.0, 32.13200378417969 }    ,{ -50.0, 0.0 }    ,{ 0.0, 0.0 }    },
        color={0, 0, 139},
        thickness=0.1,pattern =
        LinePattern.Dash,
        smooth=Smooth.None))
            ;        
        connect(temperature_sensor_001.port_b[4],port_b1[4])
        annotation (Line(
        points={{ -100.0, 32.13200378417969 }    ,{ -50.0, 32.13200378417969 }    ,{ -50.0, 0.0 }    ,{ 0.0, 0.0 }    },
        color={0, 0, 139},
        thickness=0.1,pattern =
        LinePattern.Dash,
        smooth=Smooth.None))
            ;        
        connect(temperature_sensor_001.port_b[5],port_b1[5])
        annotation (Line(
        points={{ -100.0, 32.13200378417969 }    ,{ -50.0, 32.13200378417969 }    ,{ -50.0, 0.0 }    ,{ 0.0, 0.0 }    },
        color={0, 0, 139},
        thickness=0.1,pattern =
        LinePattern.Dash,
        smooth=Smooth.None))
            ;        
        connect(temperature_sensor_001.port_b[6],port_b1[6])
        annotation (Line(
        points={{ -100.0, 32.13200378417969 }    ,{ -50.0, 32.13200378417969 }    ,{ -50.0, 0.0 }    ,{ 0.0, 0.0 }    },
        color={0, 0, 139},
        thickness=0.1,pattern =
        LinePattern.Dash,
        smooth=Smooth.None))
            ;        
        connect(control_1.dataBus,dataBus)
            ;end distribution;
    model emission


// Define Medium
extends Trano.BaseClasses.Containers.emission ;
package MediumW = Modelica.Media.Water.ConstantPropertyLiquidWater;
// Define Fluid Ports
FastModel.Interfaces.WaterInlet[6] port_a
 annotation (Placement(transformation(extent= {{90,44},{110,64}} ), iconTransformation(
      extent= {{90,44},{110,64}} )),iconTransformation(extent=  {{90,-60},{110,-40}} ));
FastModel.Interfaces.WaterOutlet[6] port_b annotation (Placement(transformation(extent= {{90,-64},{110,-44}} ), 
iconTransformation(extent= {{90,-64},{110,-44}} )),iconTransformation(extent=  {{90,40},{110,60}} ));
// Define Heat Transfer Ports
FastModel.Interfaces.HeatPort[6] heatPortCon
  annotation (
      Placement(transformation(extent= {{-108,42},{-88,62}} )),
      iconTransformation(extent= {{-108,42},{-88,62}} )
  );
FastModel.Interfaces.HeatPort[6] heatPortRad
  annotation (
      Placement(transformation(extent= {{-110,-60},{-90,-40}} )),
      iconTransformation(extent= {{-110,-60},{-90,-40}} )
  );

// Define Data Bus
Trano.Controls.BaseClasses.DataBus dataBus 
  annotation (
      Placement(transformation(extent= {{-118,68},{-78,108}} )), 
      iconTransformation(extent= {{-228,58},{-208,78}} )
  );
    FastModel.Hydronics.Radiator radiator_001(
    Q_flow_nominal=500.0,
    T_a_nominal=318.15,
    T_b_nominal=308.15,
    TAir_nominal=293.15,
    TRad_nominal=293.15,
    n=1.24,
    fraRad=0.3,
    nEle=1,    VWat=0.0029000000000000002,    mDry=13.15,    pressureDriven=true,
    dp_nominal=2000.0,    T_start=293.15) annotation (
    Placement(transformation(origin = { 70.53863525390625, 68.60249328613281 },
    extent = {{ 5, -5}, {-5, 5}}
)));
    FastModel.Hydronics.Valve valve_001(
    pressureDriven=true,
    m_flow_nominal=0.06,
    dpValve_nominal=10000.0,
    dpFixed_nominal=5000.0,
    R=50.0,
    l=0.0001,
    delta0=0.01) annotation (
    Placement(transformation(origin = { 100.0, 73.69255065917969 },
    extent = {{ 5, -5}, {-5, 5}}
)));
    house_infiltration_air_water_heat_pump.Components.BaseClasses.EmissionPEmission_control_001 emission_control_001(
    schedule=3600*{14,23},
    THeaSet=294.15,
    THeaSetBack=289.15,
    k=5.0) annotation (
    Placement(transformation(origin = { -29.018096923828125, 25.644996643066406 },
    extent = {{ 5, -5}, {-5, 5}}
)));
    FastModel.Hydronics.Radiator radiator_002(
    Q_flow_nominal=1500.0,
    T_a_nominal=318.15,
    T_b_nominal=308.15,
    TAir_nominal=293.15,
    TRad_nominal=293.15,
    n=1.24,
    fraRad=0.3,
    nEle=1,    VWat=0.008700000000000001,    mDry=39.45,    pressureDriven=true,
    dp_nominal=2000.0,    T_start=293.15) annotation (
    Placement(transformation(origin = { -76.49615478515625, -26.536148071289062 },
    extent = {{ 5, -5}, {-5, 5}}
)));
    FastModel.Hydronics.Valve valve_002(
    pressureDriven=true,
    m_flow_nominal=0.06,
    dpValve_nominal=10000.0,
    dpFixed_nominal=5000.0,
    R=50.0,
    l=0.0001,
    delta0=0.01) annotation (
    Placement(transformation(origin = { 54.30891418457031, -70.23175048828125 },
    extent = {{ 5, -5}, {-5, 5}}
)));
    house_infiltration_air_water_heat_pump.Components.BaseClasses.EmissionPEmission_control_002 emission_control_002(
    schedule=3600*{9, 20},
    THeaSet=294.15,
    THeaSetBack=289.15,
    k=5.0) annotation (
    Placement(transformation(origin = { 10.358856201171875, -100.0 },
    extent = {{ 5, -5}, {-5, 5}}
)));
    FastModel.Hydronics.Radiator radiator_003(
    Q_flow_nominal=600.0,
    T_a_nominal=318.15,
    T_b_nominal=308.15,
    TAir_nominal=293.15,
    TRad_nominal=293.15,
    n=1.24,
    fraRad=0.3,
    nEle=1,    VWat=0.00348,    mDry=15.780000000000001,    pressureDriven=true,
    dp_nominal=2000.0,    T_start=293.15) annotation (
    Placement(transformation(origin = { 66.01234436035156, 100.0 },
    extent = {{ 5, -5}, {-5, 5}}
)));
    FastModel.Hydronics.Valve valve_003(
    pressureDriven=true,
    m_flow_nominal=0.06,
    dpValve_nominal=10000.0,
    dpFixed_nominal=5000.0,
    R=50.0,
    l=0.0001,
    delta0=0.01) annotation (
    Placement(transformation(origin = { 55.10791015625, 12.207725524902344 },
    extent = {{ 5, -5}, {-5, 5}}
)));
    house_infiltration_air_water_heat_pump.Components.BaseClasses.EmissionPEmission_control_003 emission_control_003(
    schedule=3600*{8, 22},
    THeaSet=295.15,
    THeaSetBack=289.15,
    k=5.0) annotation (
    Placement(transformation(origin = { 13.545181274414062, -12.269172668457031 },
    extent = {{ 5, -5}, {-5, 5}}
)));
    FastModel.Hydronics.Radiator radiator_006(
    Q_flow_nominal=400.0,
    T_a_nominal=318.15,
    T_b_nominal=308.15,
    TAir_nominal=293.15,
    TRad_nominal=293.15,
    n=1.24,
    fraRad=0.3,
    nEle=1,    VWat=0.00232,    mDry=10.52,    pressureDriven=true,
    dp_nominal=2000.0,    T_start=293.15) annotation (
    Placement(transformation(origin = { 71.53062438964844, 82.24075317382812 },
    extent = {{ 5, -5}, {-5, 5}}
)));
    FastModel.Hydronics.Valve valve_006(
    pressureDriven=true,
    m_flow_nominal=0.06,
    dpValve_nominal=10000.0,
    dpFixed_nominal=5000.0,
    R=50.0,
    l=0.0001,
    delta0=0.01) annotation (
    Placement(transformation(origin = { -25.529457092285156, 28.126327514648438 },
    extent = {{ 5, -5}, {-5, 5}}
)));
    house_infiltration_air_water_heat_pump.Components.BaseClasses.EmissionPEmission_control_006 emission_control_006(
    schedule=3600*{6,22},
    THeaSet=295.15,
    THeaSetBack=289.15,
    k=5.0) annotation (
    Placement(transformation(origin = { 15.438652038574219, -44.422401428222656 },
    extent = {{ 5, -5}, {-5, 5}}
)));
    FastModel.Hydronics.Radiator radiator_004(
    Q_flow_nominal=600.0,
    T_a_nominal=318.15,
    T_b_nominal=308.15,
    TAir_nominal=293.15,
    TRad_nominal=293.15,
    n=1.24,
    fraRad=0.3,
    nEle=1,    VWat=0.00348,    mDry=15.780000000000001,    pressureDriven=true,
    dp_nominal=2000.0,    T_start=293.15) annotation (
    Placement(transformation(origin = { 80.99560546875, -21.199310302734375 },
    extent = {{ 5, -5}, {-5, 5}}
)));
    FastModel.Hydronics.Valve valve_004(
    pressureDriven=true,
    m_flow_nominal=0.06,
    dpValve_nominal=10000.0,
    dpFixed_nominal=5000.0,
    R=50.0,
    l=0.0001,
    delta0=0.01) annotation (
    Placement(transformation(origin = { -83.64595794677734, 62.03501892089844 },
    extent = {{ 5, -5}, {-5, 5}}
)));
    house_infiltration_air_water_heat_pump.Components.BaseClasses.EmissionPEmission_control_004 emission_control_004(
    schedule=3600*{8,23},
    THeaSet=294.15,
    THeaSetBack=289.15,
    k=5.0) annotation (
    Placement(transformation(origin = { -71.7021484375, 40.42976379394531 },
    extent = {{ 5, -5}, {-5, 5}}
)));
    FastModel.Hydronics.Radiator radiator_005(
    Q_flow_nominal=400.0,
    T_a_nominal=318.15,
    T_b_nominal=308.15,
    TAir_nominal=293.15,
    TRad_nominal=293.15,
    n=1.24,
    fraRad=0.3,
    nEle=1,    VWat=0.00232,    mDry=10.52,    pressureDriven=true,
    dp_nominal=2000.0,    T_start=293.15) annotation (
    Placement(transformation(origin = { -21.231643676757812, -41.3419303894043 },
    extent = {{ 5, -5}, {-5, 5}}
)));
    FastModel.Hydronics.Valve valve_005(
    pressureDriven=true,
    m_flow_nominal=0.06,
    dpValve_nominal=10000.0,
    dpFixed_nominal=5000.0,
    R=50.0,
    l=0.0001,
    delta0=0.01) annotation (
    Placement(transformation(origin = { 11.231216430664062, -14.660514831542969 },
    extent = {{ 5, -5}, {-5, 5}}
)));
    house_infiltration_air_water_heat_pump.Components.BaseClasses.EmissionPEmission_control_005 emission_control_005(
    schedule=3600*{8,23},
    THeaSet=291.15,
    THeaSetBack=289.15,
    k=5.0) annotation (
    Placement(transformation(origin = { -100.0, 81.50959777832031 },
    extent = {{ 5, -5}, {-5, 5}}
)));
equation        
        connect(radiator_001.heatPortCon,heatPortCon[1])
        annotation (Line(
        points={{ 70.53863525390625, 68.60249328613281 }    ,{ 35.269317626953125, 68.60249328613281 }    ,{ 35.269317626953125, 0.0 }    ,{ 0.0, 0.0 }    },
        color={0, 0, 139},
        thickness=0.1,pattern =
        LinePattern.Dash,
        smooth=Smooth.None))
            ;        
        connect(radiator_001.heatPortRad,heatPortRad[1])
        annotation (Line(
        points={{ 70.53863525390625, 68.60249328613281 }    ,{ 35.269317626953125, 68.60249328613281 }    ,{ 35.269317626953125, 0.0 }    ,{ 0.0, 0.0 }    },
        color={0, 0, 139},
        thickness=0.1,pattern =
        LinePattern.Dash,
        smooth=Smooth.None))
            ;        
        connect(radiator_001.port_b[1],valve_001.port_a[1])
        annotation (Line(
        points={{ 70.53863525390625, 68.60249328613281 }    ,{ 85.26931762695312, 68.60249328613281 }    ,{ 85.26931762695312, 73.69255065917969 }    ,{ 100.0, 73.69255065917969 }    },
        color={255,204,51},
        thickness=0.1,pattern =
        LinePattern.Solid,
        smooth=Smooth.None))
            ;        
        connect(valve_001.y,emission_control_001.y)
        annotation (Line(
        points={{ 100.0, 73.69255065917969 }    ,{ 35.49095153808594, 73.69255065917969 }    ,{ 35.49095153808594, 25.644996643066406 }    ,{ -29.018096923828125, 25.644996643066406 }    },
        color={255,204,51},
        thickness=0.1,pattern =
        LinePattern.Solid,
        smooth=Smooth.None))
            ;        
        connect(valve_001.port_b[1],port_b[1])
        annotation (Line(
        points={{ 100.0, 73.69255065917969 }    ,{ 50.0, 73.69255065917969 }    ,{ 50.0, 0.0 }    ,{ 0.0, 0.0 }    },
        color={0, 0, 139},
        thickness=0.1,pattern =
        LinePattern.Dash,
        smooth=Smooth.None))
            ;        
        connect(radiator_002.heatPortCon,heatPortCon[2])
        annotation (Line(
        points={{ -76.49615478515625, -26.536148071289062 }    ,{ -38.248077392578125, -26.536148071289062 }    ,{ -38.248077392578125, 0.0 }    ,{ 0.0, 0.0 }    },
        color={0, 0, 139},
        thickness=0.1,pattern =
        LinePattern.Dash,
        smooth=Smooth.None))
            ;        
        connect(radiator_002.heatPortRad,heatPortRad[2])
        annotation (Line(
        points={{ -76.49615478515625, -26.536148071289062 }    ,{ -38.248077392578125, -26.536148071289062 }    ,{ -38.248077392578125, 0.0 }    ,{ 0.0, 0.0 }    },
        color={0, 0, 139},
        thickness=0.1,pattern =
        LinePattern.Dash,
        smooth=Smooth.None))
            ;        
        connect(radiator_002.port_b[1],valve_002.port_a[1])
        annotation (Line(
        points={{ -76.49615478515625, -26.536148071289062 }    ,{ -11.093620300292969, -26.536148071289062 }    ,{ -11.093620300292969, -70.23175048828125 }    ,{ 54.30891418457031, -70.23175048828125 }    },
        color={255,204,51},
        thickness=0.1,pattern =
        LinePattern.Solid,
        smooth=Smooth.None))
            ;        
        connect(valve_002.y,emission_control_002.y)
        annotation (Line(
        points={{ 54.30891418457031, -70.23175048828125 }    ,{ 32.333885192871094, -70.23175048828125 }    ,{ 32.333885192871094, -100.0 }    ,{ 10.358856201171875, -100.0 }    },
        color={255,204,51},
        thickness=0.1,pattern =
        LinePattern.Solid,
        smooth=Smooth.None))
            ;        
        connect(valve_002.port_b[1],port_b[2])
        annotation (Line(
        points={{ 54.30891418457031, -70.23175048828125 }    ,{ 27.154457092285156, -70.23175048828125 }    ,{ 27.154457092285156, 0.0 }    ,{ 0.0, 0.0 }    },
        color={0, 0, 139},
        thickness=0.1,pattern =
        LinePattern.Dash,
        smooth=Smooth.None))
            ;        
        connect(radiator_003.heatPortCon,heatPortCon[3])
        annotation (Line(
        points={{ 66.01234436035156, 100.0 }    ,{ 33.00617218017578, 100.0 }    ,{ 33.00617218017578, 0.0 }    ,{ 0.0, 0.0 }    },
        color={0, 0, 139},
        thickness=0.1,pattern =
        LinePattern.Dash,
        smooth=Smooth.None))
            ;        
        connect(radiator_003.heatPortRad,heatPortRad[3])
        annotation (Line(
        points={{ 66.01234436035156, 100.0 }    ,{ 33.00617218017578, 100.0 }    ,{ 33.00617218017578, 0.0 }    ,{ 0.0, 0.0 }    },
        color={0, 0, 139},
        thickness=0.1,pattern =
        LinePattern.Dash,
        smooth=Smooth.None))
            ;        
        connect(radiator_003.port_b[1],valve_003.port_a[1])
        annotation (Line(
        points={{ 66.01234436035156, 100.0 }    ,{ 60.56012725830078, 100.0 }    ,{ 60.56012725830078, 12.207725524902344 }    ,{ 55.10791015625, 12.207725524902344 }    },
        color={255,204,51},
        thickness=0.1,pattern =
        LinePattern.Solid,
        smooth=Smooth.None))
            ;        
        connect(valve_003.y,emission_control_003.y)
        annotation (Line(
        points={{ 55.10791015625, 12.207725524902344 }    ,{ 34.32654571533203, 12.207725524902344 }    ,{ 34.32654571533203, -12.269172668457031 }    ,{ 13.545181274414062, -12.269172668457031 }    },
        color={255,204,51},
        thickness=0.1,pattern =
        LinePattern.Solid,
        smooth=Smooth.None))
            ;        
        connect(valve_003.port_b[1],port_b[3])
        annotation (Line(
        points={{ 55.10791015625, 12.207725524902344 }    ,{ 27.553955078125, 12.207725524902344 }    ,{ 27.553955078125, 0.0 }    ,{ 0.0, 0.0 }    },
        color={0, 0, 139},
        thickness=0.1,pattern =
        LinePattern.Dash,
        smooth=Smooth.None))
            ;        
        connect(radiator_006.heatPortCon,heatPortCon[4])
        annotation (Line(
        points={{ 71.53062438964844, 82.24075317382812 }    ,{ 35.76531219482422, 82.24075317382812 }    ,{ 35.76531219482422, 0.0 }    ,{ 0.0, 0.0 }    },
        color={0, 0, 139},
        thickness=0.1,pattern =
        LinePattern.Dash,
        smooth=Smooth.None))
            ;        
        connect(radiator_006.heatPortRad,heatPortRad[4])
        annotation (Line(
        points={{ 71.53062438964844, 82.24075317382812 }    ,{ 35.76531219482422, 82.24075317382812 }    ,{ 35.76531219482422, 0.0 }    ,{ 0.0, 0.0 }    },
        color={0, 0, 139},
        thickness=0.1,pattern =
        LinePattern.Dash,
        smooth=Smooth.None))
            ;        
        connect(radiator_006.port_b[1],valve_006.port_a[1])
        annotation (Line(
        points={{ 71.53062438964844, 82.24075317382812 }    ,{ 23.00058364868164, 82.24075317382812 }    ,{ 23.00058364868164, 28.126327514648438 }    ,{ -25.529457092285156, 28.126327514648438 }    },
        color={255,204,51},
        thickness=0.1,pattern =
        LinePattern.Solid,
        smooth=Smooth.None))
            ;        
        connect(valve_006.y,emission_control_006.y)
        annotation (Line(
        points={{ -25.529457092285156, 28.126327514648438 }    ,{ -5.045402526855469, 28.126327514648438 }    ,{ -5.045402526855469, -44.422401428222656 }    ,{ 15.438652038574219, -44.422401428222656 }    },
        color={255,204,51},
        thickness=0.1,pattern =
        LinePattern.Solid,
        smooth=Smooth.None))
            ;        
        connect(valve_006.port_b[1],port_b[4])
        annotation (Line(
        points={{ -25.529457092285156, 28.126327514648438 }    ,{ -12.764728546142578, 28.126327514648438 }    ,{ -12.764728546142578, 0.0 }    ,{ 0.0, 0.0 }    },
        color={0, 0, 139},
        thickness=0.1,pattern =
        LinePattern.Dash,
        smooth=Smooth.None))
            ;        
        connect(radiator_004.heatPortCon,heatPortCon[5])
        annotation (Line(
        points={{ 80.99560546875, -21.199310302734375 }    ,{ 40.497802734375, -21.199310302734375 }    ,{ 40.497802734375, 0.0 }    ,{ 0.0, 0.0 }    },
        color={0, 0, 139},
        thickness=0.1,pattern =
        LinePattern.Dash,
        smooth=Smooth.None))
            ;        
        connect(radiator_004.heatPortRad,heatPortRad[5])
        annotation (Line(
        points={{ 80.99560546875, -21.199310302734375 }    ,{ 40.497802734375, -21.199310302734375 }    ,{ 40.497802734375, 0.0 }    ,{ 0.0, 0.0 }    },
        color={0, 0, 139},
        thickness=0.1,pattern =
        LinePattern.Dash,
        smooth=Smooth.None))
            ;        
        connect(radiator_004.port_b[1],valve_004.port_a[1])
        annotation (Line(
        points={{ 80.99560546875, -21.199310302734375 }    ,{ -1.3251762390136719, -21.199310302734375 }    ,{ -1.3251762390136719, 62.03501892089844 }    ,{ -83.64595794677734, 62.03501892089844 }    },
        color={255,204,51},
        thickness=0.1,pattern =
        LinePattern.Solid,
        smooth=Smooth.None))
            ;        
        connect(valve_004.y,emission_control_004.y)
        annotation (Line(
        points={{ -83.64595794677734, 62.03501892089844 }    ,{ -77.67405319213867, 62.03501892089844 }    ,{ -77.67405319213867, 40.42976379394531 }    ,{ -71.7021484375, 40.42976379394531 }    },
        color={255,204,51},
        thickness=0.1,pattern =
        LinePattern.Solid,
        smooth=Smooth.None))
            ;        
        connect(valve_004.port_b[1],port_b[5])
        annotation (Line(
        points={{ -83.64595794677734, 62.03501892089844 }    ,{ -41.82297897338867, 62.03501892089844 }    ,{ -41.82297897338867, 0.0 }    ,{ 0.0, 0.0 }    },
        color={0, 0, 139},
        thickness=0.1,pattern =
        LinePattern.Dash,
        smooth=Smooth.None))
            ;        
        connect(radiator_005.heatPortCon,heatPortCon[6])
        annotation (Line(
        points={{ -21.231643676757812, -41.3419303894043 }    ,{ -10.615821838378906, -41.3419303894043 }    ,{ -10.615821838378906, 0.0 }    ,{ 0.0, 0.0 }    },
        color={0, 0, 139},
        thickness=0.1,pattern =
        LinePattern.Dash,
        smooth=Smooth.None))
            ;        
        connect(radiator_005.heatPortRad,heatPortRad[6])
        annotation (Line(
        points={{ -21.231643676757812, -41.3419303894043 }    ,{ -10.615821838378906, -41.3419303894043 }    ,{ -10.615821838378906, 0.0 }    ,{ 0.0, 0.0 }    },
        color={0, 0, 139},
        thickness=0.1,pattern =
        LinePattern.Dash,
        smooth=Smooth.None))
            ;        
        connect(radiator_005.port_b[1],valve_005.port_a[1])
        annotation (Line(
        points={{ -21.231643676757812, -41.3419303894043 }    ,{ -5.000213623046875, -41.3419303894043 }    ,{ -5.000213623046875, -14.660514831542969 }    ,{ 11.231216430664062, -14.660514831542969 }    },
        color={255,204,51},
        thickness=0.1,pattern =
        LinePattern.Solid,
        smooth=Smooth.None))
            ;        
        connect(valve_005.y,emission_control_005.y)
        annotation (Line(
        points={{ 11.231216430664062, -14.660514831542969 }    ,{ -44.38439178466797, -14.660514831542969 }    ,{ -44.38439178466797, 81.50959777832031 }    ,{ -100.0, 81.50959777832031 }    },
        color={255,204,51},
        thickness=0.1,pattern =
        LinePattern.Solid,
        smooth=Smooth.None))
            ;        
        connect(valve_005.port_b[1],port_b[6])
        annotation (Line(
        points={{ 11.231216430664062, -14.660514831542969 }    ,{ 5.615608215332031, -14.660514831542969 }    ,{ 5.615608215332031, 0.0 }    ,{ 0.0, 0.0 }    },
        color={0, 0, 139},
        thickness=0.1,pattern =
        LinePattern.Dash,
        smooth=Smooth.None))
            ;        
        connect(radiator_001.port_a[1],port_a[1])
        annotation (Line(
        points={{ 70.53863525390625, 68.60249328613281 }    ,{ 35.269317626953125, 68.60249328613281 }    ,{ 35.269317626953125, 0.0 }    ,{ 0.0, 0.0 }    },
        color={0, 0, 139},
        thickness=0.1,pattern =
        LinePattern.Dash,
        smooth=Smooth.None))
            ;        
        connect(radiator_002.port_a[1],port_a[2])
        annotation (Line(
        points={{ -76.49615478515625, -26.536148071289062 }    ,{ -38.248077392578125, -26.536148071289062 }    ,{ -38.248077392578125, 0.0 }    ,{ 0.0, 0.0 }    },
        color={0, 0, 139},
        thickness=0.1,pattern =
        LinePattern.Dash,
        smooth=Smooth.None))
            ;        
        connect(radiator_003.port_a[1],port_a[3])
        annotation (Line(
        points={{ 66.01234436035156, 100.0 }    ,{ 33.00617218017578, 100.0 }    ,{ 33.00617218017578, 0.0 }    ,{ 0.0, 0.0 }    },
        color={0, 0, 139},
        thickness=0.1,pattern =
        LinePattern.Dash,
        smooth=Smooth.None))
            ;        
        connect(radiator_004.port_a[1],port_a[4])
        annotation (Line(
        points={{ 80.99560546875, -21.199310302734375 }    ,{ 40.497802734375, -21.199310302734375 }    ,{ 40.497802734375, 0.0 }    ,{ 0.0, 0.0 }    },
        color={0, 0, 139},
        thickness=0.1,pattern =
        LinePattern.Dash,
        smooth=Smooth.None))
            ;        
        connect(radiator_005.port_a[1],port_a[5])
        annotation (Line(
        points={{ -21.231643676757812, -41.3419303894043 }    ,{ -10.615821838378906, -41.3419303894043 }    ,{ -10.615821838378906, 0.0 }    ,{ 0.0, 0.0 }    },
        color={0, 0, 139},
        thickness=0.1,pattern =
        LinePattern.Dash,
        smooth=Smooth.None))
            ;        
        connect(radiator_006.port_a[1],port_a[6])
        annotation (Line(
        points={{ 71.53062438964844, 82.24075317382812 }    ,{ 35.76531219482422, 82.24075317382812 }    ,{ 35.76531219482422, 0.0 }    ,{ 0.0, 0.0 }    },
        color={0, 0, 139},
        thickness=0.1,pattern =
        LinePattern.Dash,
        smooth=Smooth.None))
            ;        
        connect(emission_control_001.dataBus,dataBus)
            ;        
        connect(emission_control_002.dataBus,dataBus)
            ;        
        connect(emission_control_003.dataBus,dataBus)
            ;        
        connect(emission_control_006.dataBus,dataBus)
            ;        
        connect(emission_control_004.dataBus,dataBus)
            ;        
        connect(emission_control_005.dataBus,dataBus)
            ;end emission;
    model envelope

package Data "Constructions and glazings of the building"
  package Constructions "Opaque constructions, layers from the outside"
    record cavity_wall_001 = house_infiltration_air_water_heat_pump.FastModel.Data.Construction(
    nLay=6,
    x={0.18, 0.09, 0.02, 0.05, 0.14, 0.01},
    k={0.036, 0.3, 0.118, 0.036, 0.6, 0.25},
    c={840.0, 880.0, 1006.0, 840.0, 840.0, 1000.0},
    d={80.0, 850.0, 1.2, 80.0, 975.0, 900.0},
    absIR_a=0.85,
    absIR_b=0.85,
    absSol_a=0.65,
    absSol_b=0.65) "cavity_wall_001";
    record floor_001 = house_infiltration_air_water_heat_pump.FastModel.Data.Construction(
    nLay=4,
    x={0.2, 0.04, 0.05, 0.1},
    k={1.4, 0.036, 0.6, 0.11},
    c={840.0, 1470.0, 840.0, 1880.0},
    d={2100.0, 26.0, 1100.0, 550.0},
    absIR_a=0.85,
    absIR_b=0.85,
    absSol_a=0.65,
    absSol_b=0.65) "floor_001";
    record innerwall_001 = house_infiltration_air_water_heat_pump.FastModel.Data.Construction(
    nLay=3,
    x={0.02, 0.14, 0.02},
    k={0.5, 0.54, 0.5},
    c={1000.0, 840.0, 1000.0},
    d={1300.0, 1400.0, 1300.0},
    absIR_a=0.85,
    absIR_b=0.85,
    absSol_a=0.65,
    absSol_b=0.65) "innerwall_001";
    record roof_001 = house_infiltration_air_water_heat_pump.FastModel.Data.Construction(
    nLay=3,
    x={0.025, 0.2, 0.02},
    k={1.4, 0.036, 0.5},
    c={840.0, 840.0, 1000.0},
    d={2100.0, 80.0, 1300.0},
    absIR_a=0.85,
    absIR_b=0.85,
    absSol_a=0.65,
    absSol_b=0.65) "roof_001";
  end Constructions;

  package Glazing "Glazings, panes from the outside"
    record simple_001 = house_infiltration_air_water_heat_pump.FastModel.Data.Glazing(
    nPan=2,
    x={0.003, 0.003},
    d={2500.0, 2500.0},
    c={840.0, 840.0},
    RPan={0.003, 0.003},
    RGap={0.1877970851},
    tau={0.3620364551, 0.3602843178, 0.3548441495, 0.3450413818, 0.3292491647, 0.3037865332, 0.2607847706, 0.1864602554, 0.07422317154, 0, 0.2766700621},
    absPan={{0.339707731, 0.3412568993, 0.3458636541, 0.3533802372, 0.3634622278, 0.3753342232, 0.3869545994, 0.3908491099, 0.3502546765, 0, 0.3755567822}, {0.1961030798, 0.1965488107, 0.1977545322, 0.1992495931, 0.1999435273, 0.1974565349, 0.1867032328, 0.1575537563, 0.09391933875, 0, 0.1866426998}},
    absIR_a=0.84,
    absIR_b=0.84,
    UFra=1.4) "simple_001";
  end Glazing;
end Data;

// Define Medium Package
extends Trano.BaseClasses.Containers.envelope ;
replaceable package Medium = Modelica.Media.Air.SimpleAir
  constrainedby Modelica.Media.Interfaces.PartialMedium

  annotation (choicesAllMatching = true);

// Define Heat Transfer Ports
FastModel.Interfaces.HeatPort[6] heatPortCon
  annotation (
      Placement(transformation(extent= {{90,40},{110,60}} )),
      iconTransformation(extent= {{90,40},{110,60}} )
  );

FastModel.Interfaces.HeatPort[6] heatPortCon1
  annotation (
      Placement(transformation(extent= {{90,40},{110,60}} )),
      iconTransformation(extent= {{-4,98},{6,108}} )
  );

FastModel.Interfaces.HeatPort[6] heatPortRad

  annotation (
      Placement(transformation(extent= {{90,-62},{110,-42}} )),
      iconTransformation(extent= {{90,-62},{110,-42}} )
  );
  FastModel.Interfaces.RealOutput y[0] annotation (Placement(transformation(
      extent= {{-100,-16},{-134,18}} ), iconTransformation(extent= {{-100,-16},{-134,18}} )));
// Define Data Bus
Trano.Controls.BaseClasses.DataBus dataBus 
  annotation (Placement(transformation(extent= {{-20,80},{20,120}} )),iconTransformation(extent=  {{-228,58},{-208,78}} ));

// Define Fluid Ports
FastModel.Ventilation.AirOutlet[0] ports_b
  annotation (Placement(transformation(extent= {{-106,34},{-96,78}} ), iconTransformation(
      extent= {{-106,34},{-96,78}} )), iconTransformation(extent=  {{-106,30},{-92,86}} ));

FastModel.Ventilation.AirInlet[0] ports_a
  annotation ( Placement(transformation(extent= {{-104,-80},{-94,-34}} ), iconTransformation(
      extent= {{-104,-80},{-94,-34}} )),iconTransformation(extent=  {{-108,-92},{-94,-40}} ));
    FastModel.Zones.Zone bedroom_1_001(
    nSurf=5,
    AFlo=11.3,
    hRoo=2.4,
    mSenFac=1.0,
    T_start=294.15,    ACH=0.15,    T0Rad=293.15) annotation (
    Placement(transformation(origin = { -15.611907958984375, 86.69157409667969 },
    extent = {{ 5, -5}, {-5, 5}}
)));
    FastModel.Envelope.OuterWall externalwall_0(
    constructionType=house_infiltration_air_water_heat_pump.Data.Constructions.cavity_wall_001(),
    A=7.776,
    azi=3.14,
    til=FastModel.Types.Tilt.Wall) annotation (
    Placement(transformation(origin = { 14.479850769042969, -93.47847747802734 },
    extent = {{ 5, -5}, {-5, 5}}
)));
    FastModel.Envelope.Window window_0(
    glazing=house_infiltration_air_water_heat_pump.Data.Glazing.simple_001(),
    A=1.248,
    frac=0.1,
    azi=3.14,
    til=FastModel.Types.Tilt.Wall) annotation (
    Placement(transformation(origin = { -79.95030212402344, -39.46318817138672 },
    extent = {{ 5, -5}, {-5, 5}}
)));
    FastModel.Envelope.BoundaryWall flooronground_0(
    constructionType=house_infiltration_air_water_heat_pump.Data.Constructions.floor_001(),
    A=11.3,    TGro=283.15,    til=FastModel.Types.Tilt.Floor) annotation (
    Placement(transformation(origin = { -0.611907958984375, 106.69157409667969 },
    extent = {{ 3, -3}, {-3, 3}}
)));
    house_infiltration_air_water_heat_pump.Components.BaseClasses.InternalGainsOccupancy_1 occupancy_1 annotation (
    Placement(transformation(origin = { -30.611907958984375, 86.69157409667969 },
    extent = {{ 3, -3}, {-3, 3}}
)));
    FastModel.Zones.Zone livingroom_001(
    nSurf=7,
    AFlo=27.11,
    hRoo=2.4,
    mSenFac=1.0,
    T_start=294.15,    ACH=0.15,    T0Rad=293.15) annotation (
    Placement(transformation(origin = { 100.0, 58.93927001953125 },
    extent = {{ 5, -5}, {-5, 5}}
)));
    FastModel.Envelope.OuterWall externalwall_1(
    constructionType=house_infiltration_air_water_heat_pump.Data.Constructions.cavity_wall_001(),
    A=4.66,
    azi=0.0,
    til=FastModel.Types.Tilt.Wall) annotation (
    Placement(transformation(origin = { 90.68536376953125, 96.61573791503906 },
    extent = {{ 5, -5}, {-5, 5}}
)));
    FastModel.Envelope.OuterWall externalwall_2(
    constructionType=house_infiltration_air_water_heat_pump.Data.Constructions.cavity_wall_001(),
    A=14.8,
    azi=1.57,
    til=FastModel.Types.Tilt.Wall) annotation (
    Placement(transformation(origin = { 60.34898376464844, -84.75076293945312 },
    extent = {{ 5, -5}, {-5, 5}}
)));
    FastModel.Envelope.Window window_1(
    glazing=house_infiltration_air_water_heat_pump.Data.Glazing.simple_001(),
    A=4.0,
    frac=0.1,
    azi=0.0,
    til=FastModel.Types.Tilt.Wall) annotation (
    Placement(transformation(origin = { -36.931766510009766, -22.213836669921875 },
    extent = {{ 5, -5}, {-5, 5}}
)));
    FastModel.Envelope.Window window_2(
    glazing=house_infiltration_air_water_heat_pump.Data.Glazing.simple_001(),
    A=3.2,
    frac=0.1,
    azi=1.57,
    til=FastModel.Types.Tilt.Wall) annotation (
    Placement(transformation(origin = { 87.35540771484375, -33.37586975097656 },
    extent = {{ 5, -5}, {-5, 5}}
)));
    FastModel.Envelope.BoundaryWall flooronground_1(
    constructionType=house_infiltration_air_water_heat_pump.Data.Constructions.floor_001(),
    A=27.11,    TGro=283.15,    til=FastModel.Types.Tilt.Floor) annotation (
    Placement(transformation(origin = { 115.0, 78.93927001953125 },
    extent = {{ 3, -3}, {-3, 3}}
)));
    house_infiltration_air_water_heat_pump.Components.BaseClasses.InternalGainsOccupancy_2 occupancy_2 annotation (
    Placement(transformation(origin = { 85.0, 58.93927001953125 },
    extent = {{ 3, -3}, {-3, 3}}
)));
    FastModel.Zones.Zone kitchen_001(
    nSurf=4,
    AFlo=11.28,
    hRoo=2.4,
    mSenFac=1.0,
    T_start=294.15,    ACH=0.15,    T0Rad=293.15) annotation (
    Placement(transformation(origin = { 1.069488525390625, 84.09353637695312 },
    extent = {{ 5, -5}, {-5, 5}}
)));
    FastModel.Envelope.OuterWall externalwall_3(
    constructionType=house_infiltration_air_water_heat_pump.Data.Constructions.cavity_wall_001(),
    A=7.04,
    azi=0.0,
    til=FastModel.Types.Tilt.Wall) annotation (
    Placement(transformation(origin = { -94.45824432373047, 42.98081970214844 },
    extent = {{ 5, -5}, {-5, 5}}
)));
    FastModel.Envelope.Window window_3(
    glazing=house_infiltration_air_water_heat_pump.Data.Glazing.simple_001(),
    A=2.0,
    frac=0.1,
    azi=0.0,
    til=FastModel.Types.Tilt.Wall) annotation (
    Placement(transformation(origin = { 79.42135620117188, -51.16255187988281 },
    extent = {{ 5, -5}, {-5, 5}}
)));
    FastModel.Envelope.BoundaryWall flooronground_2(
    constructionType=house_infiltration_air_water_heat_pump.Data.Constructions.floor_001(),
    A=11.28,    TGro=283.15,    til=FastModel.Types.Tilt.Floor) annotation (
    Placement(transformation(origin = { 16.069488525390625, 104.09353637695312 },
    extent = {{ 3, -3}, {-3, 3}}
)));
    house_infiltration_air_water_heat_pump.Components.BaseClasses.InternalGainsOccupancy_3 occupancy_3 annotation (
    Placement(transformation(origin = { -13.930511474609375, 84.09353637695312 },
    extent = {{ 3, -3}, {-3, 3}}
)));
    FastModel.Zones.Zone bathroom_001(
    nSurf=3,
    AFlo=5.71,
    hRoo=2.4,
    mSenFac=1.0,
    T_start=294.15,    ACH=0.15,    T0Rad=293.15) annotation (
    Placement(transformation(origin = { 21.177230834960938, -64.06268310546875 },
    extent = {{ 5, -5}, {-5, 5}}
)));
    FastModel.Envelope.BoundaryWall flooronground_3(
    constructionType=house_infiltration_air_water_heat_pump.Data.Constructions.floor_001(),
    A=5.71,    TGro=283.15,    til=FastModel.Types.Tilt.Floor) annotation (
    Placement(transformation(origin = { 36.17723083496094, -64.06268310546875 },
    extent = {{ 3, -3}, {-3, 3}}
)));
    house_infiltration_air_water_heat_pump.Components.BaseClasses.InternalGainsOccupancy_4 occupancy_4 annotation (
    Placement(transformation(origin = { 6.1772308349609375, -64.06268310546875 },
    extent = {{ 3, -3}, {-3, 3}}
)));
    FastModel.Zones.Zone bedroom_2_001(
    nSurf=5,
    AFlo=15.7,
    hRoo=2.4,
    mSenFac=1.0,
    T_start=294.15,    ACH=0.15,    T0Rad=293.15) annotation (
    Placement(transformation(origin = { -72.08735656738281, -100.0 },
    extent = {{ 5, -5}, {-5, 5}}
)));
    FastModel.Envelope.OuterWall externalwall_4(
    constructionType=house_infiltration_air_water_heat_pump.Data.Constructions.cavity_wall_001(),
    A=10.964,
    azi=1.57,
    til=FastModel.Types.Tilt.Wall) annotation (
    Placement(transformation(origin = { -15.419265747070312, 60.15583801269531 },
    extent = {{ 5, -5}, {-5, 5}}
)));
    FastModel.Envelope.OuterWall externalwall_5(
    constructionType=house_infiltration_air_water_heat_pump.Data.Constructions.roof_001(),
    A=8.0,
    azi=0.0,
    til=0.611) annotation (
    Placement(transformation(origin = { 29.015411376953125, -94.08492279052734 },
    extent = {{ 5, -5}, {-5, 5}}
)));
    FastModel.Envelope.OuterWall externalwall_6(
    constructionType=house_infiltration_air_water_heat_pump.Data.Constructions.roof_001(),
    A=8.0,
    azi=3.14,
    til=0.611) annotation (
    Placement(transformation(origin = { -88.17157745361328, 88.91645812988281 },
    extent = {{ 5, -5}, {-5, 5}}
)));
    FastModel.Envelope.Window window_4(
    glazing=house_infiltration_air_water_heat_pump.Data.Glazing.simple_001(),
    A=1.536,
    frac=0.1,
    azi=1.57,
    til=FastModel.Types.Tilt.Wall) annotation (
    Placement(transformation(origin = { 60.20637512207031, 69.86740112304688 },
    extent = {{ 5, -5}, {-5, 5}}
)));
    house_infiltration_air_water_heat_pump.Components.BaseClasses.InternalGainsOccupancy_5 occupancy_5 annotation (
    Placement(transformation(origin = { -87.08735656738281, -100.0 },
    extent = {{ 3, -3}, {-3, 3}}
)));
    FastModel.Zones.Zone bedroom_3_001(
    nSurf=4,
    AFlo=17.0,
    hRoo=2.4,
    mSenFac=1.0,
    T_start=294.15,    ACH=0.15,    T0Rad=293.15) annotation (
    Placement(transformation(origin = { 21.489356994628906, 92.087158203125 },
    extent = {{ 5, -5}, {-5, 5}}
)));
    FastModel.Envelope.OuterWall externalwall_7(
    constructionType=house_infiltration_air_water_heat_pump.Data.Constructions.roof_001(),
    A=9.0,
    azi=0.0,
    til=0.611) annotation (
    Placement(transformation(origin = { 23.65534210205078, 19.952056884765625 },
    extent = {{ 5, -5}, {-5, 5}}
)));
    FastModel.Envelope.OuterWall externalwall_8(
    constructionType=house_infiltration_air_water_heat_pump.Data.Constructions.roof_001(),
    A=9.0,
    azi=3.14,
    til=0.611) annotation (
    Placement(transformation(origin = { 62.74760437011719, -29.046897888183594 },
    extent = {{ 5, -5}, {-5, 5}}
)));
    house_infiltration_air_water_heat_pump.Components.BaseClasses.InternalGainsOccupancy_6 occupancy_6 annotation (
    Placement(transformation(origin = { 6.489356994628906, 92.087158203125 },
    extent = {{ 3, -3}, {-3, 3}}
)));
    house_infiltration_air_water_heat_pump.Components.BaseClasses.WeatherWeather weather annotation (
    Placement(transformation(origin = { 96.11564636230469, -67.500244140625 },
    extent = {{ 5, -5}, {-5, 5}}
)));
    FastModel.Envelope.InternalWall internal_bedroom_2_001_livingroom_001_innerwall(
    constructionType=house_infiltration_air_water_heat_pump.Data.Constructions.innerwall_001(),
    A=22.0,
    azi=0,
    til=FastModel.Types.Tilt.Ceiling) annotation (
    Placement(transformation(origin = { -12.382942199707031, -24.443832397460938 },
    extent = {{ 5, -5}, {-5, 5}}
)));
    FastModel.Envelope.InternalWall internal_bedroom_1_001_bathroom_001_innerwall(
    constructionType=house_infiltration_air_water_heat_pump.Data.Constructions.innerwall_001(),
    A=6.48,
    azi=0,
    til=FastModel.Types.Tilt.Wall) annotation (
    Placement(transformation(origin = { -8.886688232421875, 29.001541137695312 },
    extent = {{ 5, -5}, {-5, 5}}
)));
    FastModel.Envelope.InternalWall internal_livingroom_001_kitchen_001_innerwall(
    constructionType=house_infiltration_air_water_heat_pump.Data.Constructions.innerwall_001(),
    A=7.22,
    azi=0,
    til=FastModel.Types.Tilt.Wall) annotation (
    Placement(transformation(origin = { -100.0, 100.0 },
    extent = {{ 5, -5}, {-5, 5}}
)));
    FastModel.Envelope.InternalWall internal_bedroom_3_001_bathroom_001_innerwall(
    constructionType=house_infiltration_air_water_heat_pump.Data.Constructions.innerwall_001(),
    A=5.72,
    azi=0,
    til=FastModel.Types.Tilt.Ceiling) annotation (
    Placement(transformation(origin = { -7.2293548583984375, -40.50750732421875 },
    extent = {{ 5, -5}, {-5, 5}}
)));
    FastModel.Envelope.InternalWall internal_bedroom_3_001_bedroom_1_001_innerwall(
    constructionType=house_infiltration_air_water_heat_pump.Data.Constructions.innerwall_001(),
    A=3.0,
    azi=0,
    til=FastModel.Types.Tilt.Ceiling) annotation (
    Placement(transformation(origin = { 29.781356811523438, 43.40425109863281 },
    extent = {{ 5, -5}, {-5, 5}}
)));
equation        
        connect(bedroom_1_001.propsBus[1],externalwall_0.propsBus_a)
        annotation (Line(
        points={{ -15.611907958984375, 86.69157409667969 }    ,{ -0.5660285949707031, 86.69157409667969 }    ,{ -0.5660285949707031, -93.47847747802734 }    ,{ 14.479850769042969, -93.47847747802734 }    },
        color={255,204,51},
        thickness=0.1,pattern =
        LinePattern.Solid,
        smooth=Smooth.None))
            ;        
        connect(bedroom_1_001.propsBus[2],window_0.propsBus_a)
        annotation (Line(
        points={{ -15.611907958984375, 86.69157409667969 }    ,{ -47.781105041503906, 86.69157409667969 }    ,{ -47.781105041503906, -39.46318817138672 }    ,{ -79.95030212402344, -39.46318817138672 }    },
        color={255,204,51},
        thickness=0.1,pattern =
        LinePattern.Solid,
        smooth=Smooth.None))
            ;        
        connect(bedroom_1_001.propsBus[3],flooronground_0.propsBus_a)
        annotation (Line(
        points={{ -15.611907958984375, 86.69157409667969 }    ,{ -8.111907958984375, 86.69157409667969 }    ,{ -8.111907958984375, 106.69157409667969 }    ,{ -0.611907958984375, 106.69157409667969 }    },
        color={255,204,51},
        thickness=0.1,pattern =
        LinePattern.Solid,
        smooth=Smooth.None))
            ;        
        connect(bedroom_1_001.heaPorAir,heatPortCon[1])
        annotation (Line(
        points={{ -15.611907958984375, 86.69157409667969 }    ,{ -7.8059539794921875, 86.69157409667969 }    ,{ -7.8059539794921875, 0.0 }    ,{ 0.0, 0.0 }    },
        color={0, 0, 139},
        thickness=0.1,pattern =
        LinePattern.Dash,
        smooth=Smooth.None))
            ;        
        connect(bedroom_1_001.heaPorRad,heatPortRad[1])
        annotation (Line(
        points={{ -15.611907958984375, 86.69157409667969 }    ,{ -7.8059539794921875, 86.69157409667969 }    ,{ -7.8059539794921875, 0.0 }    ,{ 0.0, 0.0 }    },
        color={0, 0, 139},
        thickness=0.1,pattern =
        LinePattern.Dash,
        smooth=Smooth.None))
            ;        
        connect(bedroom_1_001.qGai_flow,occupancy_1.gai)
        annotation (Line(
        points={{ -15.611907958984375, 86.69157409667969 }    ,{ -23.111907958984375, 86.69157409667969 }    ,{ -23.111907958984375, 86.69157409667969 }    ,{ -30.611907958984375, 86.69157409667969 }    },
        color={255,204,51},
        thickness=0.1,pattern =
        LinePattern.Solid,
        smooth=Smooth.None))
            ;        
        connect(bedroom_1_001.weaBus,weather.weaBus)
        annotation (Line(
        points={{ -15.611907958984375, 86.69157409667969 }    ,{ 40.251869201660156, 86.69157409667969 }    ,{ 40.251869201660156, -67.500244140625 }    ,{ 96.11564636230469, -67.500244140625 }    },
        color={255,204,51},
        thickness=0.1,pattern =
        LinePattern.Solid,
        smooth=Smooth.None))
            ;        
        connect(bedroom_1_001.propsBus[4],internal_bedroom_1_001_bathroom_001_innerwall.propsBus_a)
        annotation (Line(
        points={{ -15.611907958984375, 86.69157409667969 }    ,{ -12.249298095703125, 86.69157409667969 }    ,{ -12.249298095703125, 29.001541137695312 }    ,{ -8.886688232421875, 29.001541137695312 }    },
        color={255,204,51},
        thickness=0.1,pattern =
        LinePattern.Solid,
        smooth=Smooth.None))
            ;        
        connect(bedroom_1_001.propsBus[5],internal_bedroom_3_001_bedroom_1_001_innerwall.propsBus_a)
        annotation (Line(
        points={{ -15.611907958984375, 86.69157409667969 }    ,{ 7.084724426269531, 86.69157409667969 }    ,{ 7.084724426269531, 43.40425109863281 }    ,{ 29.781356811523438, 43.40425109863281 }    },
        color={255,204,51},
        thickness=0.1,pattern =
        LinePattern.Solid,
        smooth=Smooth.None))
            ;        
        connect(livingroom_001.propsBus[1],externalwall_1.propsBus_a)
        annotation (Line(
        points={{ 100.0, 58.93927001953125 }    ,{ 95.34268188476562, 58.93927001953125 }    ,{ 95.34268188476562, 96.61573791503906 }    ,{ 90.68536376953125, 96.61573791503906 }    },
        color={255,204,51},
        thickness=0.1,pattern =
        LinePattern.Solid,
        smooth=Smooth.None))
            ;        
        connect(livingroom_001.propsBus[2],externalwall_2.propsBus_a)
        annotation (Line(
        points={{ 100.0, 58.93927001953125 }    ,{ 80.17449188232422, 58.93927001953125 }    ,{ 80.17449188232422, -84.75076293945312 }    ,{ 60.34898376464844, -84.75076293945312 }    },
        color={255,204,51},
        thickness=0.1,pattern =
        LinePattern.Solid,
        smooth=Smooth.None))
            ;        
        connect(livingroom_001.propsBus[3],window_1.propsBus_a)
        annotation (Line(
        points={{ 100.0, 58.93927001953125 }    ,{ 31.534116744995117, 58.93927001953125 }    ,{ 31.534116744995117, -22.213836669921875 }    ,{ -36.931766510009766, -22.213836669921875 }    },
        color={255,204,51},
        thickness=0.1,pattern =
        LinePattern.Solid,
        smooth=Smooth.None))
            ;        
        connect(livingroom_001.propsBus[4],window_2.propsBus_a)
        annotation (Line(
        points={{ 100.0, 58.93927001953125 }    ,{ 93.67770385742188, 58.93927001953125 }    ,{ 93.67770385742188, -33.37586975097656 }    ,{ 87.35540771484375, -33.37586975097656 }    },
        color={255,204,51},
        thickness=0.1,pattern =
        LinePattern.Solid,
        smooth=Smooth.None))
            ;        
        connect(livingroom_001.propsBus[5],flooronground_1.propsBus_a)
        annotation (Line(
        points={{ 100.0, 58.93927001953125 }    ,{ 107.5, 58.93927001953125 }    ,{ 107.5, 78.93927001953125 }    ,{ 115.0, 78.93927001953125 }    },
        color={255,204,51},
        thickness=0.1,pattern =
        LinePattern.Solid,
        smooth=Smooth.None))
            ;        
        connect(livingroom_001.heaPorAir,heatPortCon[2])
        annotation (Line(
        points={{ 100.0, 58.93927001953125 }    ,{ 50.0, 58.93927001953125 }    ,{ 50.0, 0.0 }    ,{ 0.0, 0.0 }    },
        color={0, 0, 139},
        thickness=0.1,pattern =
        LinePattern.Dash,
        smooth=Smooth.None))
            ;        
        connect(livingroom_001.heaPorRad,heatPortRad[2])
        annotation (Line(
        points={{ 100.0, 58.93927001953125 }    ,{ 50.0, 58.93927001953125 }    ,{ 50.0, 0.0 }    ,{ 0.0, 0.0 }    },
        color={0, 0, 139},
        thickness=0.1,pattern =
        LinePattern.Dash,
        smooth=Smooth.None))
            ;        
        connect(livingroom_001.qGai_flow,occupancy_2.gai)
        annotation (Line(
        points={{ 100.0, 58.93927001953125 }    ,{ 92.5, 58.93927001953125 }    ,{ 92.5, 58.93927001953125 }    ,{ 85.0, 58.93927001953125 }    },
        color={255,204,51},
        thickness=0.1,pattern =
        LinePattern.Solid,
        smooth=Smooth.None))
            ;        
        connect(livingroom_001.weaBus,weather.weaBus)
        annotation (Line(
        points={{ 100.0, 58.93927001953125 }    ,{ 98.05782318115234, 58.93927001953125 }    ,{ 98.05782318115234, -67.500244140625 }    ,{ 96.11564636230469, -67.500244140625 }    },
        color={255,204,51},
        thickness=0.1,pattern =
        LinePattern.Solid,
        smooth=Smooth.None))
            ;        
        connect(livingroom_001.propsBus[6],internal_bedroom_2_001_livingroom_001_innerwall.propsBus_a)
        annotation (Line(
        points={{ 100.0, 58.93927001953125 }    ,{ 43.808528900146484, 58.93927001953125 }    ,{ 43.808528900146484, -24.443832397460938 }    ,{ -12.382942199707031, -24.443832397460938 }    },
        color={255,204,51},
        thickness=0.1,pattern =
        LinePattern.Solid,
        smooth=Smooth.None))
            ;        
        connect(livingroom_001.propsBus[7],internal_livingroom_001_kitchen_001_innerwall.propsBus_a)
        annotation (Line(
        points={{ 100.0, 58.93927001953125 }    ,{ 0.0, 58.93927001953125 }    ,{ 0.0, 100.0 }    ,{ -100.0, 100.0 }    },
        color={255,204,51},
        thickness=0.1,pattern =
        LinePattern.Solid,
        smooth=Smooth.None))
            ;        
        connect(kitchen_001.propsBus[1],externalwall_3.propsBus_a)
        annotation (Line(
        points={{ 1.069488525390625, 84.09353637695312 }    ,{ -46.69437789916992, 84.09353637695312 }    ,{ -46.69437789916992, 42.98081970214844 }    ,{ -94.45824432373047, 42.98081970214844 }    },
        color={255,204,51},
        thickness=0.1,pattern =
        LinePattern.Solid,
        smooth=Smooth.None))
            ;        
        connect(kitchen_001.propsBus[2],window_3.propsBus_a)
        annotation (Line(
        points={{ 1.069488525390625, 84.09353637695312 }    ,{ 40.24542236328125, 84.09353637695312 }    ,{ 40.24542236328125, -51.16255187988281 }    ,{ 79.42135620117188, -51.16255187988281 }    },
        color={255,204,51},
        thickness=0.1,pattern =
        LinePattern.Solid,
        smooth=Smooth.None))
            ;        
        connect(kitchen_001.propsBus[3],flooronground_2.propsBus_a)
        annotation (Line(
        points={{ 1.069488525390625, 84.09353637695312 }    ,{ 8.569488525390625, 84.09353637695312 }    ,{ 8.569488525390625, 104.09353637695312 }    ,{ 16.069488525390625, 104.09353637695312 }    },
        color={255,204,51},
        thickness=0.1,pattern =
        LinePattern.Solid,
        smooth=Smooth.None))
            ;        
        connect(kitchen_001.heaPorAir,heatPortCon[3])
        annotation (Line(
        points={{ 1.069488525390625, 84.09353637695312 }    ,{ 0.5347442626953125, 84.09353637695312 }    ,{ 0.5347442626953125, 0.0 }    ,{ 0.0, 0.0 }    },
        color={0, 0, 139},
        thickness=0.1,pattern =
        LinePattern.Dash,
        smooth=Smooth.None))
            ;        
        connect(kitchen_001.heaPorRad,heatPortRad[3])
        annotation (Line(
        points={{ 1.069488525390625, 84.09353637695312 }    ,{ 0.5347442626953125, 84.09353637695312 }    ,{ 0.5347442626953125, 0.0 }    ,{ 0.0, 0.0 }    },
        color={0, 0, 139},
        thickness=0.1,pattern =
        LinePattern.Dash,
        smooth=Smooth.None))
            ;        
        connect(kitchen_001.qGai_flow,occupancy_3.gai)
        annotation (Line(
        points={{ 1.069488525390625, 84.09353637695312 }    ,{ -6.430511474609375, 84.09353637695312 }    ,{ -6.430511474609375, 84.09353637695312 }    ,{ -13.930511474609375, 84.09353637695312 }    },
        color={255,204,51},
        thickness=0.1,pattern =
        LinePattern.Solid,
        smooth=Smooth.None))
            ;        
        connect(kitchen_001.weaBus,weather.weaBus)
        annotation (Line(
        points={{ 1.069488525390625, 84.09353637695312 }    ,{ 48.592567443847656, 84.09353637695312 }    ,{ 48.592567443847656, -67.500244140625 }    ,{ 96.11564636230469, -67.500244140625 }    },
        color={255,204,51},
        thickness=0.1,pattern =
        LinePattern.Solid,
        smooth=Smooth.None))
            ;        
        connect(kitchen_001.propsBus[4],internal_livingroom_001_kitchen_001_innerwall.propsBus_b)
        annotation (Line(
        points={{ 1.069488525390625, 84.09353637695312 }    ,{ -49.46525573730469, 84.09353637695312 }    ,{ -49.46525573730469, 100.0 }    ,{ -100.0, 100.0 }    },
        color={255,204,51},
        thickness=0.1,pattern =
        LinePattern.Solid,
        smooth=Smooth.None))
            ;        
        connect(bathroom_001.propsBus[1],flooronground_3.propsBus_a)
        annotation (Line(
        points={{ 21.177230834960938, -64.06268310546875 }    ,{ 28.677230834960938, -64.06268310546875 }    ,{ 28.677230834960938, -64.06268310546875 }    ,{ 36.17723083496094, -64.06268310546875 }    },
        color={255,204,51},
        thickness=0.1,pattern =
        LinePattern.Solid,
        smooth=Smooth.None))
            ;        
        connect(bathroom_001.heaPorAir,heatPortCon[4])
        annotation (Line(
        points={{ 21.177230834960938, -64.06268310546875 }    ,{ 10.588615417480469, -64.06268310546875 }    ,{ 10.588615417480469, 0.0 }    ,{ 0.0, 0.0 }    },
        color={0, 0, 139},
        thickness=0.1,pattern =
        LinePattern.Dash,
        smooth=Smooth.None))
            ;        
        connect(bathroom_001.heaPorRad,heatPortRad[4])
        annotation (Line(
        points={{ 21.177230834960938, -64.06268310546875 }    ,{ 10.588615417480469, -64.06268310546875 }    ,{ 10.588615417480469, 0.0 }    ,{ 0.0, 0.0 }    },
        color={0, 0, 139},
        thickness=0.1,pattern =
        LinePattern.Dash,
        smooth=Smooth.None))
            ;        
        connect(bathroom_001.qGai_flow,occupancy_4.gai)
        annotation (Line(
        points={{ 21.177230834960938, -64.06268310546875 }    ,{ 13.677230834960938, -64.06268310546875 }    ,{ 13.677230834960938, -64.06268310546875 }    ,{ 6.1772308349609375, -64.06268310546875 }    },
        color={255,204,51},
        thickness=0.1,pattern =
        LinePattern.Solid,
        smooth=Smooth.None))
            ;        
        connect(bathroom_001.weaBus,weather.weaBus)
        annotation (Line(
        points={{ 21.177230834960938, -64.06268310546875 }    ,{ 58.64643859863281, -64.06268310546875 }    ,{ 58.64643859863281, -67.500244140625 }    ,{ 96.11564636230469, -67.500244140625 }    },
        color={255,204,51},
        thickness=0.1,pattern =
        LinePattern.Solid,
        smooth=Smooth.None))
            ;        
        connect(bathroom_001.propsBus[2],internal_bedroom_1_001_bathroom_001_innerwall.propsBus_b)
        annotation (Line(
        points={{ 21.177230834960938, -64.06268310546875 }    ,{ 6.145271301269531, -64.06268310546875 }    ,{ 6.145271301269531, 29.001541137695312 }    ,{ -8.886688232421875, 29.001541137695312 }    },
        color={255,204,51},
        thickness=0.1,pattern =
        LinePattern.Solid,
        smooth=Smooth.None))
            ;        
        connect(bathroom_001.propsBus[3],internal_bedroom_3_001_bathroom_001_innerwall.propsBus_a)
        annotation (Line(
        points={{ 21.177230834960938, -64.06268310546875 }    ,{ 6.97393798828125, -64.06268310546875 }    ,{ 6.97393798828125, -40.50750732421875 }    ,{ -7.2293548583984375, -40.50750732421875 }    },
        color={255,204,51},
        thickness=0.1,pattern =
        LinePattern.Solid,
        smooth=Smooth.None))
            ;        
        connect(bedroom_2_001.propsBus[1],externalwall_4.propsBus_a)
        annotation (Line(
        points={{ -72.08735656738281, -100.0 }    ,{ -43.75331115722656, -100.0 }    ,{ -43.75331115722656, 60.15583801269531 }    ,{ -15.419265747070312, 60.15583801269531 }    },
        color={255,204,51},
        thickness=0.1,pattern =
        LinePattern.Solid,
        smooth=Smooth.None))
            ;        
        connect(bedroom_2_001.propsBus[2],externalwall_5.propsBus_a)
        annotation (Line(
        points={{ -72.08735656738281, -100.0 }    ,{ -21.535972595214844, -100.0 }    ,{ -21.535972595214844, -94.08492279052734 }    ,{ 29.015411376953125, -94.08492279052734 }    },
        color={255,204,51},
        thickness=0.1,pattern =
        LinePattern.Solid,
        smooth=Smooth.None))
            ;        
        connect(bedroom_2_001.propsBus[3],externalwall_6.propsBus_a)
        annotation (Line(
        points={{ -72.08735656738281, -100.0 }    ,{ -80.12946701049805, -100.0 }    ,{ -80.12946701049805, 88.91645812988281 }    ,{ -88.17157745361328, 88.91645812988281 }    },
        color={255,204,51},
        thickness=0.1,pattern =
        LinePattern.Solid,
        smooth=Smooth.None))
            ;        
        connect(bedroom_2_001.propsBus[4],window_4.propsBus_a)
        annotation (Line(
        points={{ -72.08735656738281, -100.0 }    ,{ -5.94049072265625, -100.0 }    ,{ -5.94049072265625, 69.86740112304688 }    ,{ 60.20637512207031, 69.86740112304688 }    },
        color={255,204,51},
        thickness=0.1,pattern =
        LinePattern.Solid,
        smooth=Smooth.None))
            ;        
        connect(bedroom_2_001.heaPorAir,heatPortCon[5])
        annotation (Line(
        points={{ -72.08735656738281, -100.0 }    ,{ -36.043678283691406, -100.0 }    ,{ -36.043678283691406, 0.0 }    ,{ 0.0, 0.0 }    },
        color={0, 0, 139},
        thickness=0.1,pattern =
        LinePattern.Dash,
        smooth=Smooth.None))
            ;        
        connect(bedroom_2_001.heaPorRad,heatPortRad[5])
        annotation (Line(
        points={{ -72.08735656738281, -100.0 }    ,{ -36.043678283691406, -100.0 }    ,{ -36.043678283691406, 0.0 }    ,{ 0.0, 0.0 }    },
        color={0, 0, 139},
        thickness=0.1,pattern =
        LinePattern.Dash,
        smooth=Smooth.None))
            ;        
        connect(bedroom_2_001.qGai_flow,occupancy_5.gai)
        annotation (Line(
        points={{ -72.08735656738281, -100.0 }    ,{ -79.58735656738281, -100.0 }    ,{ -79.58735656738281, -100.0 }    ,{ -87.08735656738281, -100.0 }    },
        color={255,204,51},
        thickness=0.1,pattern =
        LinePattern.Solid,
        smooth=Smooth.None))
            ;        
        connect(bedroom_2_001.weaBus,weather.weaBus)
        annotation (Line(
        points={{ -72.08735656738281, -100.0 }    ,{ 12.014144897460938, -100.0 }    ,{ 12.014144897460938, -67.500244140625 }    ,{ 96.11564636230469, -67.500244140625 }    },
        color={255,204,51},
        thickness=0.1,pattern =
        LinePattern.Solid,
        smooth=Smooth.None))
            ;        
        connect(bedroom_2_001.propsBus[5],internal_bedroom_2_001_livingroom_001_innerwall.propsBus_b)
        annotation (Line(
        points={{ -72.08735656738281, -100.0 }    ,{ -42.23514938354492, -100.0 }    ,{ -42.23514938354492, -24.443832397460938 }    ,{ -12.382942199707031, -24.443832397460938 }    },
        color={255,204,51},
        thickness=0.1,pattern =
        LinePattern.Solid,
        smooth=Smooth.None))
            ;        
        connect(bedroom_3_001.propsBus[1],externalwall_7.propsBus_a)
        annotation (Line(
        points={{ 21.489356994628906, 92.087158203125 }    ,{ 22.572349548339844, 92.087158203125 }    ,{ 22.572349548339844, 19.952056884765625 }    ,{ 23.65534210205078, 19.952056884765625 }    },
        color={255,204,51},
        thickness=0.1,pattern =
        LinePattern.Solid,
        smooth=Smooth.None))
            ;        
        connect(bedroom_3_001.propsBus[2],externalwall_8.propsBus_a)
        annotation (Line(
        points={{ 21.489356994628906, 92.087158203125 }    ,{ 42.11848068237305, 92.087158203125 }    ,{ 42.11848068237305, -29.046897888183594 }    ,{ 62.74760437011719, -29.046897888183594 }    },
        color={255,204,51},
        thickness=0.1,pattern =
        LinePattern.Solid,
        smooth=Smooth.None))
            ;        
        connect(bedroom_3_001.heaPorAir,heatPortCon[6])
        annotation (Line(
        points={{ 21.489356994628906, 92.087158203125 }    ,{ 10.744678497314453, 92.087158203125 }    ,{ 10.744678497314453, 0.0 }    ,{ 0.0, 0.0 }    },
        color={0, 0, 139},
        thickness=0.1,pattern =
        LinePattern.Dash,
        smooth=Smooth.None))
            ;        
        connect(bedroom_3_001.heaPorRad,heatPortRad[6])
        annotation (Line(
        points={{ 21.489356994628906, 92.087158203125 }    ,{ 10.744678497314453, 92.087158203125 }    ,{ 10.744678497314453, 0.0 }    ,{ 0.0, 0.0 }    },
        color={0, 0, 139},
        thickness=0.1,pattern =
        LinePattern.Dash,
        smooth=Smooth.None))
            ;        
        connect(bedroom_3_001.qGai_flow,occupancy_6.gai)
        annotation (Line(
        points={{ 21.489356994628906, 92.087158203125 }    ,{ 13.989356994628906, 92.087158203125 }    ,{ 13.989356994628906, 92.087158203125 }    ,{ 6.489356994628906, 92.087158203125 }    },
        color={255,204,51},
        thickness=0.1,pattern =
        LinePattern.Solid,
        smooth=Smooth.None))
            ;        
        connect(bedroom_3_001.weaBus,weather.weaBus)
        annotation (Line(
        points={{ 21.489356994628906, 92.087158203125 }    ,{ 58.8025016784668, 92.087158203125 }    ,{ 58.8025016784668, -67.500244140625 }    ,{ 96.11564636230469, -67.500244140625 }    },
        color={255,204,51},
        thickness=0.1,pattern =
        LinePattern.Solid,
        smooth=Smooth.None))
            ;        
        connect(bedroom_3_001.propsBus[3],internal_bedroom_3_001_bathroom_001_innerwall.propsBus_b)
        annotation (Line(
        points={{ 21.489356994628906, 92.087158203125 }    ,{ 7.130001068115234, 92.087158203125 }    ,{ 7.130001068115234, -40.50750732421875 }    ,{ -7.2293548583984375, -40.50750732421875 }    },
        color={255,204,51},
        thickness=0.1,pattern =
        LinePattern.Solid,
        smooth=Smooth.None))
            ;        
        connect(bedroom_3_001.propsBus[4],internal_bedroom_3_001_bedroom_1_001_innerwall.propsBus_b)
        annotation (Line(
        points={{ 21.489356994628906, 92.087158203125 }    ,{ 25.635356903076172, 92.087158203125 }    ,{ 25.635356903076172, 43.40425109863281 }    ,{ 29.781356811523438, 43.40425109863281 }    },
        color={255,204,51},
        thickness=0.1,pattern =
        LinePattern.Solid,
        smooth=Smooth.None))
            ;        
        connect(occupancy_1.dataBus,dataBus)
            ;        
        connect(occupancy_2.dataBus,dataBus)
            ;        
        connect(occupancy_3.dataBus,dataBus)
            ;        
        connect(occupancy_4.dataBus,dataBus)
            ;        
        connect(occupancy_5.dataBus,dataBus)
            ;        
        connect(occupancy_6.dataBus,dataBus)
            ;        
        connect(weather.dataBus,dataBus)
            ;        
        connect(bathroom_001.heaPorAir,heatPortCon1[1])
            ;        
        connect(bedroom_1_001.heaPorAir,heatPortCon1[2])
            ;        
        connect(bedroom_2_001.heaPorAir,heatPortCon1[3])
            ;        
        connect(bedroom_3_001.heaPorAir,heatPortCon1[4])
            ;        
        connect(kitchen_001.heaPorAir,heatPortCon1[5])
            ;        
        connect(livingroom_001.heaPorAir,heatPortCon1[6])
            ;end envelope;
    model production


extends Trano.BaseClasses.Containers.production;
// Define Parameter

// Define Medium Package
package MediumW = Modelica.Media.Water.ConstantPropertyLiquidWater;

// Define Fluid Ports
FastModel.Interfaces.WaterInlet port_a1
    annotation (
        Placement(transformation(extent= {{-110,-58},{-90,-38}} )),
        iconTransformation(extent= {{-110,-58},{-90,-38}} )
    );

FastModel.Interfaces.WaterOutlet port_b1
    annotation (
        Placement(transformation(extent= {{-110,40},{-90,60}} )),
        iconTransformation(extent= {{-110,38},{-90,58}} )
    );

// Define Data Bus
Trano.Controls.BaseClasses.DataBus dataBus 
    annotation (
        Placement(transformation(extent= {{-120,52},{-80,92}} )),  
        iconTransformation(extent= {{-228,58},{-208,78}} )
    );
    FastModel.Controls.HeatPumpControl boiler_001_control(
    TSet=318.15,    demand=boiler_control_001.y,
    TOut=boiler_001.weaBus.TDryBul,
    TBuf=boiler_001.T,
    TConOut=boiler_001.TConOut) "Control of boiler_001";
house_infiltration_air_water_heat_pump.Components.BaseClasses.HeatPumpBoiler_001 boiler_001(
    nPorts_a=1,
    nPorts_b=1,
    Q_flow_nominal=3500.0,
    TSet=318.15,    useStorageTank=true,
    VTan=0.15,
    hTan=1.0,
    dIns=0.1,
    pressureDriven=true,
    m_flow_nominal=0.125,
    y=boiler_001_control.y) annotation (
    Placement(transformation(origin = { 100.0, 100.0 },
    extent = {{ 5, -5}, {-5, 5}}
)));
    house_infiltration_air_water_heat_pump.Components.BaseClasses.BoilerDemandBoiler_control_001 boiler_control_001(n=1)annotation (
    Placement(transformation(origin = { -100.0, -100.0 },
    extent = {{ 5, -5}, {-5, 5}}
)));
equation        
        connect(boiler_001.port_a[1],port_a1)
        annotation (Line(
        points={{ 100.0, 100.0 }    ,{ 50.0, 100.0 }    ,{ 50.0, 0.0 }    ,{ 0.0, 0.0 }    },
        color={0, 0, 139},
        thickness=0.1,pattern =
        LinePattern.Dash,
        smooth=Smooth.None))
            ;        
        connect(boiler_001.port_b[1],port_b1)
        annotation (Line(
        points={{ 100.0, 100.0 }    ,{ 50.0, 100.0 }    ,{ 50.0, 0.0 }    ,{ 0.0, 0.0 }    },
        color={0, 0, 139},
        thickness=0.1,pattern =
        LinePattern.Dash,
        smooth=Smooth.None))
            ;        
        connect(boiler_001.dataBus,dataBus)
            ;        
        connect(boiler_control_001.dataBus,dataBus)
            ;end production;
    model bus


extends Trano.BaseClasses.Containers.bus;
// Define Medium Package
package Medium = Modelica.Media.Air.SimpleAir;

// Define Fluid Ports

// Define Heat Transfer Ports
FastModel.Interfaces.HeatPort[6] heatPortCon

  annotation (
      Placement(transformation(extent= {{-108,42},{-88,62}} )),
      iconTransformation(extent= {{-108,42},{-88,62}} )
  );
// Define Data Bus
Trano.Controls.BaseClasses.DataBus dataBus 
  annotation (
      Placement(transformation(extent= {{-118,68},{-78,108}} )), 
      iconTransformation(extent= {{-228,58},{-208,78}} )
  );

    house_infiltration_air_water_heat_pump.Components.BaseClasses.DataServer data_bus annotation (
    Placement(transformation(origin = { 0.0, 0.0 },
    extent = {{ 5, -5}, {-5, 5}}
)));
equation        
        connect(data_bus.port[1],heatPortCon[1])
        annotation (Line(
        points={{ 0.0, 0.0 }    ,{ 0.0, 0.0 }    ,{ 0.0, 0.0 }    ,{ 0.0, 0.0 }    },
        color={0, 0, 139},
        thickness=0.1,pattern =
        LinePattern.Dash,
        smooth=Smooth.None))
            ;        
        connect(data_bus.port[2],heatPortCon[2])
        annotation (Line(
        points={{ 0.0, 0.0 }    ,{ 0.0, 0.0 }    ,{ 0.0, 0.0 }    ,{ 0.0, 0.0 }    },
        color={0, 0, 139},
        thickness=0.1,pattern =
        LinePattern.Dash,
        smooth=Smooth.None))
            ;        
        connect(data_bus.port[3],heatPortCon[3])
        annotation (Line(
        points={{ 0.0, 0.0 }    ,{ 0.0, 0.0 }    ,{ 0.0, 0.0 }    ,{ 0.0, 0.0 }    },
        color={0, 0, 139},
        thickness=0.1,pattern =
        LinePattern.Dash,
        smooth=Smooth.None))
            ;        
        connect(data_bus.port[4],heatPortCon[4])
        annotation (Line(
        points={{ 0.0, 0.0 }    ,{ 0.0, 0.0 }    ,{ 0.0, 0.0 }    ,{ 0.0, 0.0 }    },
        color={0, 0, 139},
        thickness=0.1,pattern =
        LinePattern.Dash,
        smooth=Smooth.None))
            ;        
        connect(data_bus.port[5],heatPortCon[5])
        annotation (Line(
        points={{ 0.0, 0.0 }    ,{ 0.0, 0.0 }    ,{ 0.0, 0.0 }    ,{ 0.0, 0.0 }    },
        color={0, 0, 139},
        thickness=0.1,pattern =
        LinePattern.Dash,
        smooth=Smooth.None))
            ;        
        connect(data_bus.port[6],heatPortCon[6])
        annotation (Line(
        points={{ 0.0, 0.0 }    ,{ 0.0, 0.0 }    ,{ 0.0, 0.0 }    ,{ 0.0, 0.0 }    },
        color={0, 0, 139},
        thickness=0.1,pattern =
        LinePattern.Dash,
        smooth=Smooth.None))
            ;        
        connect(data_bus.dataBus,dataBus)
        annotation (Line(
        points={{ 0.0, 0.0 }    ,{ 0.0, 0.0 }    ,{ 0.0, 0.0 }    ,{ 0.0, 0.0 }    },
        color={255,204,51},
        thickness=0.1,pattern =
        LinePattern.Solid,
        smooth=Smooth.None))
            ;end bus;

model building

Components.Containers.distribution distribution1 annotation (Placement(transformation(extent={{-4.0,0.0},{16.0,20.0}})));
Components.Containers.emission emission1 annotation (Placement(transformation(extent={{-44.0,0.0},{-24.0,20.0}})));
Components.Containers.envelope envelope1 annotation (Placement(transformation(extent={{-84.0,0.0},{-64.0,20.0}})));
Components.Containers.production production1 annotation (Placement(transformation(extent={{36.0,0.0},{56.0,20.0}})));
Components.Containers.bus bus1 annotation (Placement(transformation(extent={{-84.0,30.0},{-64.0,50.0}})));
FastModel.Interfaces.WeatherInputs weather_inputs "Weather data: inputs of the model";
FastModel.Interfaces.GainInputs occupancy_1_gai "Internal gains per floor area: inputs of the model";
FastModel.Interfaces.GainInputs occupancy_2_gai "Internal gains per floor area: inputs of the model";
FastModel.Interfaces.GainInputs occupancy_3_gai "Internal gains per floor area: inputs of the model";
FastModel.Interfaces.GainInputs occupancy_4_gai "Internal gains per floor area: inputs of the model";
FastModel.Interfaces.GainInputs occupancy_5_gai "Internal gains per floor area: inputs of the model";
FastModel.Interfaces.GainInputs occupancy_6_gai "Internal gains per floor area: inputs of the model";
equation
connect(distribution1.port_a1[1],
emission1.port_b[1])
annotation (Line(points={{-24,
          4.6},{-8,4.6},{-8,5.2},{-4,5.2}}, color={0,127,255}));
connect(distribution1.port_a1[2],
emission1.port_b[2])
annotation (Line(points={{-24,
          4.6},{-8,4.6},{-8,5.2},{-4,5.2}}, color={0,127,255}));
connect(distribution1.port_a1[3],
emission1.port_b[3])
annotation (Line(points={{-24,
          4.6},{-8,4.6},{-8,5.2},{-4,5.2}}, color={0,127,255}));
connect(distribution1.port_a1[4],
emission1.port_b[4])
annotation (Line(points={{-24,
          4.6},{-8,4.6},{-8,5.2},{-4,5.2}}, color={0,127,255}));
connect(distribution1.port_a1[5],
emission1.port_b[5])
annotation (Line(points={{-24,
          4.6},{-8,4.6},{-8,5.2},{-4,5.2}}, color={0,127,255}));
connect(distribution1.port_a1[6],
emission1.port_b[6])
annotation (Line(points={{-24,
          4.6},{-8,4.6},{-8,5.2},{-4,5.2}}, color={0,127,255}));
connect(distribution1.port_b,
production1.port_a1)
annotation (Line(points={{16,5},{32,5},{32,5.2},{36,5.2}},
                                          color={0,127,255}));
connect(distribution1.port_a,
production1.port_b1)
annotation (Line(points={{15.8,15},{30,15},{30,15},{36,15}},
                                          color={0,127,255}));
connect(distribution1.port_b1[1],
emission1.port_a[1])
annotation (Line(points={{-24,15.4},{-22,15},{-4,15}}, color={0,127,255}));
connect(distribution1.port_b1[2],
emission1.port_a[2])
annotation (Line(points={{-24,15.4},{-22,15},{-4,15}}, color={0,127,255}));
connect(distribution1.port_b1[3],
emission1.port_a[3])
annotation (Line(points={{-24,15.4},{-22,15},{-4,15}}, color={0,127,255}));
connect(distribution1.port_b1[4],
emission1.port_a[4])
annotation (Line(points={{-24,15.4},{-22,15},{-4,15}}, color={0,127,255}));
connect(distribution1.port_b1[5],
emission1.port_a[5])
annotation (Line(points={{-24,15.4},{-22,15},{-4,15}}, color={0,127,255}));
connect(distribution1.port_b1[6],
emission1.port_a[6])
annotation (Line(points={{-24,15.4},{-22,15},{-4,15}}, color={0,127,255}));
connect(emission1.heatPortCon[1],
envelope1.heatPortCon[1])
annotation (Line(points={{-64,15},{-62,15.2},{-43.8,15.2}}, color={191,0,0}));
connect(emission1.heatPortRad[1],
envelope1.heatPortRad[1])
annotation (Line(points
        ={{-64,4.8},{-48,4.8},{-48,5},{-44,5}}, color={191,0,0}));
connect(emission1.heatPortCon[2],
envelope1.heatPortCon[2])
annotation (Line(points={{-64,15},{-62,15.2},{-43.8,15.2}}, color={191,0,0}));
connect(emission1.heatPortRad[2],
envelope1.heatPortRad[2])
annotation (Line(points
        ={{-64,4.8},{-48,4.8},{-48,5},{-44,5}}, color={191,0,0}));
connect(emission1.heatPortCon[3],
envelope1.heatPortCon[3])
annotation (Line(points={{-64,15},{-62,15.2},{-43.8,15.2}}, color={191,0,0}));
connect(emission1.heatPortRad[3],
envelope1.heatPortRad[3])
annotation (Line(points
        ={{-64,4.8},{-48,4.8},{-48,5},{-44,5}}, color={191,0,0}));
connect(emission1.heatPortCon[4],
envelope1.heatPortCon[4])
annotation (Line(points={{-64,15},{-62,15.2},{-43.8,15.2}}, color={191,0,0}));
connect(emission1.heatPortRad[4],
envelope1.heatPortRad[4])
annotation (Line(points
        ={{-64,4.8},{-48,4.8},{-48,5},{-44,5}}, color={191,0,0}));
connect(emission1.heatPortCon[5],
envelope1.heatPortCon[5])
annotation (Line(points={{-64,15},{-62,15.2},{-43.8,15.2}}, color={191,0,0}));
connect(emission1.heatPortRad[5],
envelope1.heatPortRad[5])
annotation (Line(points
        ={{-64,4.8},{-48,4.8},{-48,5},{-44,5}}, color={191,0,0}));
connect(emission1.heatPortCon[6],
envelope1.heatPortCon[6])
annotation (Line(points={{-64,15},{-62,15.2},{-43.8,15.2}}, color={191,0,0}));
connect(emission1.heatPortRad[6],
envelope1.heatPortRad[6])
annotation (Line(points
        ={{-64,4.8},{-48,4.8},{-48,5},{-44,5}}, color={191,0,0}));
connect(envelope1.heatPortCon1[1],
bus1.heatPortCon[1])
annotation (Line(points={{-24,
    5},{-20,5},{-20,10},{-8,10},{-8,14.8},{-4,14.8}}, color={0,127,255}));
connect(envelope1.heatPortCon1[2],
bus1.heatPortCon[2])
annotation (Line(points={{-24,
    5},{-20,5},{-20,10},{-8,10},{-8,14.8},{-4,14.8}}, color={0,127,255}));
connect(envelope1.heatPortCon1[3],
bus1.heatPortCon[3])
annotation (Line(points={{-24,
    5},{-20,5},{-20,10},{-8,10},{-8,14.8},{-4,14.8}}, color={0,127,255}));
connect(envelope1.heatPortCon1[4],
bus1.heatPortCon[4])
annotation (Line(points={{-24,
    5},{-20,5},{-20,10},{-8,10},{-8,14.8},{-4,14.8}}, color={0,127,255}));
connect(envelope1.heatPortCon1[5],
bus1.heatPortCon[5])
annotation (Line(points={{-24,
    5},{-20,5},{-20,10},{-8,10},{-8,14.8},{-4,14.8}}, color={0,127,255}));
connect(envelope1.heatPortCon1[6],
bus1.heatPortCon[6])
annotation (Line(points={{-24,
    5},{-20,5},{-20,10},{-8,10},{-8,14.8},{-4,14.8}}, color={0,127,255}));

connect(bus1.dataBus, envelope1.dataBus) annotation (Line(points={{-83.8,48.8},{-83.8,56},{-60,56},{-60,26},{-74,26},{-74,20}}, color={255,204,51}, thickness=0.5));
connect(emission1.dataBus, envelope1.dataBus) annotation (Line(points={{-95.8,16.8},{-95.8,26},{-55.8,26},{-55.8,16.8}}, color={255,204,51}, thickness=0.5));
connect(distribution1.dataBus, envelope1.dataBus) annotation (Line(points={{-95.8,16.8},{-95.8,26},{-15.8,26},{-15.8,16.8}}, color={255,204,51}, thickness=0.5));
connect(envelope1.dataBus, production1.dataBus) annotation (Line(points={{-95.8,16.8},{-95.8,26},{24.2,26},{24.2,16.8}}, color={255,204,51}, thickness=0.5));





connect(weather_inputs.HDifHor, bus1.dataBus.HDifHorWeather);
connect(weather_inputs.HDirNor, bus1.dataBus.HDirNorWeather);
connect(weather_inputs.HGloHor, bus1.dataBus.HGloHorWeather);
connect(occupancy_1_gai.QCon, bus1.dataBus.QConOccupancy_1);
connect(occupancy_2_gai.QCon, bus1.dataBus.QConOccupancy_2);
connect(occupancy_3_gai.QCon, bus1.dataBus.QConOccupancy_3);
connect(occupancy_4_gai.QCon, bus1.dataBus.QConOccupancy_4);
connect(occupancy_5_gai.QCon, bus1.dataBus.QConOccupancy_5);
connect(occupancy_6_gai.QCon, bus1.dataBus.QConOccupancy_6);
connect(occupancy_1_gai.QRad, bus1.dataBus.QRadOccupancy_1);
connect(occupancy_2_gai.QRad, bus1.dataBus.QRadOccupancy_2);
connect(occupancy_3_gai.QRad, bus1.dataBus.QRadOccupancy_3);
connect(occupancy_4_gai.QRad, bus1.dataBus.QRadOccupancy_4);
connect(occupancy_5_gai.QRad, bus1.dataBus.QRadOccupancy_5);
connect(occupancy_6_gai.QRad, bus1.dataBus.QRadOccupancy_6);
connect(weather_inputs.TBlaSky, bus1.dataBus.TBlaSkyWeather);
connect(weather_inputs.TDryBul, bus1.dataBus.TDryBulWeather);
connect(weather_inputs.winDir, bus1.dataBus.winDirWeather);
connect(weather_inputs.winSpe, bus1.dataBus.winSpeWeather);

annotation (Icon(coordinateSystem(preserveAspectRatio=false), graphics={
          Rectangle(
            extent={{-100,100},{100,-100}},
            fillColor={215,215,215},
            fillPattern=FillPattern.Solid,
            pattern=LinePattern.None),
        Rectangle(
          extent={{-74,18},{22,-40}},
            fillColor={255,255,255},
            fillPattern=FillPattern.Forward,
            pattern=LinePattern.None,
            lineColor={238,46,47}),
        Rectangle(
          extent={{-62,2},{-38,-16}},
          lineColor={238,46,47},
            fillColor={255,255,255},
            fillPattern=FillPattern.Solid),
        Rectangle(
          extent={{-14,2},{8,-16}},
          lineColor={238,46,47},
            fillColor={255,255,255},
            fillPattern=FillPattern.Solid),
        Polygon(
          points={{-78,18},{26,18},{10,46},{-66,46},{-78,18}},
            lineColor={238,46,47},
            lineThickness=0.5,
            fillColor={244,125,35},
            fillPattern=FillPattern.Solid),
          Polygon(
            points={{-60,42},{-68,22},{4,22},{6,42},{-60,42}},
            lineThickness=0.5,
            fillColor={28,108,200},
            fillPattern=FillPattern.Forward,
            pattern=LinePattern.None),
          Rectangle(
            extent={{26,0},{40,-40}},
            lineColor={0,0,0},
            pattern=LinePattern.None,
            lineThickness=0.5,
            fillColor={255,255,255},
            fillPattern=FillPattern.Solid)}),                  Diagram(
coordinateSystem(preserveAspectRatio=false)));
end building;
  end Containers;
  package BaseClasses "Components of the library with their connections to the data bus"
    model EmissionPEmission_control_001
      extends FastModel.Controls.EmissionP;
      Trano.Controls.BaseClasses.DataBus dataBus
        annotation (Placement(transformation(
      extent={{-120,-18},{-80,22}}), iconTransformation(extent={{-120,62},{-78,98}})));
    equation
      connect(dataBus.TZonBedroom_1_001, TZon);
    connect(dataBus.yValve_001, y);
    end EmissionPEmission_control_001;
    model InternalGainsOccupancy_1
      extends FastModel.Zones.InternalGains;
      Trano.Controls.BaseClasses.DataBus dataBus
        annotation (Placement(transformation(
      extent={{-120,-18},{-80,22}}), iconTransformation(extent={{-120,62},{-78,98}})));
    equation
      connect(dataBus.QConOccupancy_1, QCon);
    connect(dataBus.QRadOccupancy_1, QRad);
    end InternalGainsOccupancy_1;
    model EmissionPEmission_control_002
      extends FastModel.Controls.EmissionP;
      Trano.Controls.BaseClasses.DataBus dataBus
        annotation (Placement(transformation(
      extent={{-120,-18},{-80,22}}), iconTransformation(extent={{-120,62},{-78,98}})));
    equation
      connect(dataBus.TZonLivingroom_001, TZon);
    connect(dataBus.yValve_002, y);
    end EmissionPEmission_control_002;
    model InternalGainsOccupancy_2
      extends FastModel.Zones.InternalGains;
      Trano.Controls.BaseClasses.DataBus dataBus
        annotation (Placement(transformation(
      extent={{-120,-18},{-80,22}}), iconTransformation(extent={{-120,62},{-78,98}})));
    equation
      connect(dataBus.QConOccupancy_2, QCon);
    connect(dataBus.QRadOccupancy_2, QRad);
    end InternalGainsOccupancy_2;
    model EmissionPEmission_control_003
      extends FastModel.Controls.EmissionP;
      Trano.Controls.BaseClasses.DataBus dataBus
        annotation (Placement(transformation(
      extent={{-120,-18},{-80,22}}), iconTransformation(extent={{-120,62},{-78,98}})));
    equation
      connect(dataBus.TZonKitchen_001, TZon);
    connect(dataBus.yValve_003, y);
    end EmissionPEmission_control_003;
    model InternalGainsOccupancy_3
      extends FastModel.Zones.InternalGains;
      Trano.Controls.BaseClasses.DataBus dataBus
        annotation (Placement(transformation(
      extent={{-120,-18},{-80,22}}), iconTransformation(extent={{-120,62},{-78,98}})));
    equation
      connect(dataBus.QConOccupancy_3, QCon);
    connect(dataBus.QRadOccupancy_3, QRad);
    end InternalGainsOccupancy_3;
    model EmissionPEmission_control_006
      extends FastModel.Controls.EmissionP;
      Trano.Controls.BaseClasses.DataBus dataBus
        annotation (Placement(transformation(
      extent={{-120,-18},{-80,22}}), iconTransformation(extent={{-120,62},{-78,98}})));
    equation
      connect(dataBus.TZonBathroom_001, TZon);
    connect(dataBus.yValve_006, y);
    end EmissionPEmission_control_006;
    model InternalGainsOccupancy_4
      extends FastModel.Zones.InternalGains;
      Trano.Controls.BaseClasses.DataBus dataBus
        annotation (Placement(transformation(
      extent={{-120,-18},{-80,22}}), iconTransformation(extent={{-120,62},{-78,98}})));
    equation
      connect(dataBus.QConOccupancy_4, QCon);
    connect(dataBus.QRadOccupancy_4, QRad);
    end InternalGainsOccupancy_4;
    model EmissionPEmission_control_004
      extends FastModel.Controls.EmissionP;
      Trano.Controls.BaseClasses.DataBus dataBus
        annotation (Placement(transformation(
      extent={{-120,-18},{-80,22}}), iconTransformation(extent={{-120,62},{-78,98}})));
    equation
      connect(dataBus.TZonBedroom_2_001, TZon);
    connect(dataBus.yValve_004, y);
    end EmissionPEmission_control_004;
    model InternalGainsOccupancy_5
      extends FastModel.Zones.InternalGains;
      Trano.Controls.BaseClasses.DataBus dataBus
        annotation (Placement(transformation(
      extent={{-120,-18},{-80,22}}), iconTransformation(extent={{-120,62},{-78,98}})));
    equation
      connect(dataBus.QConOccupancy_5, QCon);
    connect(dataBus.QRadOccupancy_5, QRad);
    end InternalGainsOccupancy_5;
    model EmissionPEmission_control_005
      extends FastModel.Controls.EmissionP;
      Trano.Controls.BaseClasses.DataBus dataBus
        annotation (Placement(transformation(
      extent={{-120,-18},{-80,22}}), iconTransformation(extent={{-120,62},{-78,98}})));
    equation
      connect(dataBus.TZonBedroom_3_001, TZon);
    connect(dataBus.yValve_005, y);
    end EmissionPEmission_control_005;
    model InternalGainsOccupancy_6
      extends FastModel.Zones.InternalGains;
      Trano.Controls.BaseClasses.DataBus dataBus
        annotation (Placement(transformation(
      extent={{-120,-18},{-80,22}}), iconTransformation(extent={{-120,62},{-78,98}})));
    equation
      connect(dataBus.QConOccupancy_6, QCon);
    connect(dataBus.QRadOccupancy_6, QRad);
    end InternalGainsOccupancy_6;
    model WeatherWeather
      extends FastModel.BoundaryConditions.Weather;
      Trano.Controls.BaseClasses.DataBus dataBus
        annotation (Placement(transformation(
      extent={{-120,-18},{-80,22}}), iconTransformation(extent={{-120,62},{-78,98}})));
    equation
      connect(dataBus.TDryBulWeather, TDryBul);
    connect(dataBus.TBlaSkyWeather, TBlaSky);
    connect(dataBus.winSpeWeather, winSpe);
    connect(dataBus.winDirWeather, winDir);
    connect(dataBus.HDirNorWeather, HDirNor);
    connect(dataBus.HDifHorWeather, HDifHor);
    connect(dataBus.HGloHorWeather, HGloHor);
    connect(dataBus.TDryBul, weaBus.TDryBul);
    connect(dataBus.TBlaSky, weaBus.TBlaSky);
    connect(dataBus.winSpe, weaBus.winSpe);
    connect(dataBus.winDir, weaBus.winDir);
    connect(dataBus.HDirNor, weaBus.HDirNor);
    connect(dataBus.HDifHor, weaBus.HDifHor);
    connect(dataBus.HGloHor, weaBus.HGloHor);
    connect(dataBus.lat, weaBus.lat);
    connect(dataBus.decAng, weaBus.decAng);
    connect(dataBus.solHouAng, weaBus.solHouAng);
    connect(dataBus.cosZen, weaBus.cosZen);
    connect(dataBus.F1, weaBus.F1);
    connect(dataBus.F2, weaBus.F2);
    end WeatherWeather;
    model BoilerDemandBoiler_control_001
      extends FastModel.Controls.BoilerDemand;
      Trano.Controls.BaseClasses.DataBus dataBus
        annotation (Placement(transformation(
      extent={{-120,-18},{-80,22}}), iconTransformation(extent={{-120,62},{-78,98}})));
    equation
      connect(dataBus.yMaxControl_1, yMax[1]);
    end BoilerDemandBoiler_control_001;
    model CollectorControlControl_1
      extends FastModel.Controls.CollectorControl;
      Trano.Controls.BaseClasses.DataBus dataBus
        annotation (Placement(transformation(
      extent={{-120,-18},{-80,22}}), iconTransformation(extent={{-120,62},{-78,98}})));
    equation
      connect(dataBus.yValve_001, yVal[1]);
    connect(dataBus.yValve_002, yVal[2]);
    connect(dataBus.yValve_003, yVal[3]);
    connect(dataBus.yValve_006, yVal[4]);
    connect(dataBus.yValve_004, yVal[5]);
    connect(dataBus.yValve_005, yVal[6]);
    connect(dataBus.yMaxControl_1, yMax);end CollectorControlControl_1;
    model DataServer
      FastModel.Interfaces.HeatPort port[6] "Air of the zones";
      FastModel.Zones.AirTemperatureSensor TRoo[6] "Air temperature of the zones";
      Trano.Controls.BaseClasses.DataBus dataBus
        annotation (Placement(transformation(
      extent={{-120,-18},{-80,22}}), iconTransformation(extent={{-120,62},{-78,98}})));
    equation  connect(port[1], TRoo[1].port);  connect(port[2], TRoo[2].port);  connect(port[3], TRoo[3].port);  connect(port[4], TRoo[4].port);  connect(port[5], TRoo[5].port);  connect(port[6], TRoo[6].port);  connect(dataBus.TZonBathroom_001, TRoo[1].T);
    connect(dataBus.TZonBedroom_1_001, TRoo[2].T);
    connect(dataBus.TZonBedroom_2_001, TRoo[3].T);
    connect(dataBus.TZonBedroom_3_001, TRoo[4].T);
    connect(dataBus.TZonKitchen_001, TRoo[5].T);
    connect(dataBus.TZonLivingroom_001, TRoo[6].T);end DataServer;
    model HeatPumpBoiler_001
      extends FastModel.Hydronics.HeatPump;
      Trano.Controls.BaseClasses.DataBus dataBus
        annotation (Placement(transformation(
      extent={{-120,-18},{-80,22}}), iconTransformation(extent={{-120,62},{-78,98}})));
    equation
      connect(dataBus.TDryBul, weaBus.TDryBul);
    connect(dataBus.TBlaSky, weaBus.TBlaSky);
    connect(dataBus.winSpe, weaBus.winSpe);
    connect(dataBus.winDir, weaBus.winDir);
    connect(dataBus.HDirNor, weaBus.HDirNor);
    connect(dataBus.HDifHor, weaBus.HDifHor);
    connect(dataBus.HGloHor, weaBus.HGloHor);
    connect(dataBus.lat, weaBus.lat);
    connect(dataBus.decAng, weaBus.decAng);
    connect(dataBus.solHouAng, weaBus.solHouAng);
    connect(dataBus.cosZen, weaBus.cosZen);
    connect(dataBus.F1, weaBus.F1);
    connect(dataBus.F2, weaBus.F2);
    end HeatPumpBoiler_001;
  end BaseClasses;
end Components;

model building_mpc "house_infiltration_air_water_heat_pump: building model for MPC (FastModel), an explicit ODE of its inputs"
  extends Components.Containers.building;
end building_mpc;

model building "house_infiltration_air_water_heat_pump: building_mpc with the weather file, the occupancy schedules and the controls"
  house_infiltration_air_water_heat_pump.Trano.Occupancy.SimpleOccupancy occupancy_1(gain=[35; 70; 30], k=1/6/4, occupancy=3600*{0,6,14,24}, ACH=0.9)
  "Occupancy schedule";
  house_infiltration_air_water_heat_pump.Trano.Occupancy.SimpleOccupancy occupancy_2(gain=[35; 70; 30], k=1/6/4, occupancy=3600*{7, 19}, ACH=0.9)
  "Occupancy schedule";
  house_infiltration_air_water_heat_pump.Trano.Occupancy.SimpleOccupancy occupancy_3(gain=[35; 70; 30], k=1/6/4, occupancy=3600*{7, 19}, ACH=0.9)
  "Occupancy schedule";
  house_infiltration_air_water_heat_pump.Trano.Occupancy.SimpleOccupancy occupancy_4(gain=[35; 70; 30], k=1/6/4, occupancy=3600*{7, 19}, ACH=0.9)
  "Occupancy schedule";
  house_infiltration_air_water_heat_pump.Trano.Occupancy.SimpleOccupancy occupancy_5(gain=[35; 70; 30], k=1/6/4, occupancy=3600*{8,23}, ACH=0.9)
  "Occupancy schedule";
  house_infiltration_air_water_heat_pump.Trano.Occupancy.SimpleOccupancy occupancy_6(gain=[35; 70; 30], k=1/6/4, occupancy=3600*{8,23}, ACH=0.9)
  "Occupancy schedule";
  Buildings.BoundaryConditions.WeatherData.ReaderTMY3 weather_reader(filNam=Modelica.Utilities.Files.loadResource("modelica://IDEAS/Resources/weatherdata/BEL_VLG_Uccle.064470_TMYx.2007-2021.mos")) "Weather file";
  building_mpc mpc(envelope1(weather(lat=weather_reader.lat, lon=weather_reader.lon,
  timZon=weather_reader.timZon, alt=weather_reader.alt))) "Building model";
equation
  connect(occupancy_1.y[1], mpc.occupancy_1_gai.QRad);
connect(occupancy_1.y[2], mpc.occupancy_1_gai.QCon);
  connect(occupancy_2.y[1], mpc.occupancy_2_gai.QRad);
connect(occupancy_2.y[2], mpc.occupancy_2_gai.QCon);
  connect(occupancy_3.y[1], mpc.occupancy_3_gai.QRad);
connect(occupancy_3.y[2], mpc.occupancy_3_gai.QCon);
  connect(occupancy_4.y[1], mpc.occupancy_4_gai.QRad);
connect(occupancy_4.y[2], mpc.occupancy_4_gai.QCon);
  connect(occupancy_5.y[1], mpc.occupancy_5_gai.QRad);
connect(occupancy_5.y[2], mpc.occupancy_5_gai.QCon);
  connect(occupancy_6.y[1], mpc.occupancy_6_gai.QRad);
connect(occupancy_6.y[2], mpc.occupancy_6_gai.QCon);
  connect(weather_reader.weaBus.TDryBul, mpc.weather_inputs.TDryBul);connect(weather_reader.weaBus.TBlaSky, mpc.weather_inputs.TBlaSky);connect(weather_reader.weaBus.winSpe, mpc.weather_inputs.winSpe);connect(weather_reader.weaBus.winDir, mpc.weather_inputs.winDir);connect(weather_reader.weaBus.HDirNor, mpc.weather_inputs.HDirNor);connect(weather_reader.weaBus.HDifHor, mpc.weather_inputs.HDifHor);connect(weather_reader.weaBus.HGloHor, mpc.weather_inputs.HGloHor);
end building;
end house_infiltration_air_water_heat_pump;