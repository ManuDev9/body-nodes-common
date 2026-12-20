# body-nodes-common
Bodynodes repository for the BnCommon module

> ### DISCLAIMER
>
> This implementation follows the specifications at [commit `d9c8b7b`](https://github.com/ManuDev9/body-nodes-specs/commit/d9c8b7bf140ee9f9e2c4f882bc056a76a11d0904) rather than the latest upstream version.
>
> * Commercial bodynode systems are currently in development, and no external adopters have yet built on the open-source codebase.
> * The new codebases following the latest specs are currently being developed in house.
> * The published code remains available for independent use and adaptation.
>
> ---
>
> You can contact us to request access to them, or to get in touch, at [bodynodes.dev@gmail.com](mailto:bodynodes.dev@gmail.com).

This repository will contain all the modules in charge of:
- basic datatypes in use in all other projects
- utility functions to do data manipulation for different use cases
- higher level computation for our custom motion capture

There will be packages for python, java, csharp, and cpp, along with data to test them.

Check for the language supported versioning in each folder. If detailed info is not provided,
feel free to test the code in your environment and add your versions in the supported_version.txt
file. Raise an issue if you find any problems.



Modules:
  - BnConstants: It contains all the main constants values in use by all the projects. Version dependent
  - BnAxisConfig: This is an utility object to easily reorient the axis of bodynodes data to the main
                  application in cases where the axis references are different 
  - BnUtils: It contains various utility functions
  - MotionTracking:
    - BnMotionTracking_2Nodes: Motion Tracking object for two bodynodes. It returns the endpoint given arms data
  - RobotIK:
    - BnRobotIK_ArmZYY: Simple Inverse Kinematic object for a basic 3DoF robotic arm.
                        It returns three angles along local Z, Y, and Y given an endpoint
  - RobotMT: End to End Motion Tracking and Inverse Kinematic object. It is generic and can be constructed with any Tracking and IK object
             Given arms data returns the angles for the robot
  - BnTestCommon: It contains all the tests for the library

