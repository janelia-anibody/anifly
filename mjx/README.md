# MJX-compliant models 

This folder contains MJX-compliant models; that currently means we've removed the adhesion and fluid parts (i.e. flight), which then need to be added manually back into MJX using some to-do magic. See main folder for more info on the models.

The main differences with the standard models:
- We removed adhesion actuators.
- The fluid dynamic model used is the inertial one, not the elliptical one.
- The condim of the capsules is set to 3, as MJX doesn't support 1 for elliptical cones.
- We turn off all collisions by default, except for the claws and labrum (`contype=0`, `conaffinitiy=0`)