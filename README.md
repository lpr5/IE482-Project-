# Creating an automated race car that uses reinforcement learning to optimize the route

Team Members:
- Luke Rodriguez, lpr5@buffalo.edu

--- 

## Project Objective
Develop an autonomous racing vehicle using the PyBullet physics simulation engine, controlled by a custom, general-purpose open-source AI model. The objective is to train the model to navigate a simulated track while optimizing for speed and turning efficiency. The AI will rely exclusively on a simulated onboard camera feed to infer optimal driving paths and output real-time steering and throttle commands to the PyBullet engine, operating without explicit coordinate tracking or simulated speedometer. 


## Contributions
I will use prepackaged autonomous racing ecosystems for inspiration and an open-source general-purpose AI like PyTorch or TensorFlow. This will allow for extensive customization and integration with the RC car system we have. I will have to implement a simulation in the AI pipeline. We will also need to define a custom vehicle and tracking environment in PyBullet, capture synthetic data, and successfully interface a general-purpose computer vision model (built in PyTorch or TensorFlow) to act as a closed-loop controller within a physics-accurate simulation.


## Project Plan
We will use PyBullet to design a custom track and instantiate a vehicle model with realistic physics (friction, mass, suspension). We will attach a virtual camera sensor to the vehicle's chassis.
A Python script will act as the bridge, extracting RGB frames from the PyBullet virtual camera, preprocessing them using OpenCV, and feeding them into the AI model.
We will implement a general-purpose AI model (using PyTorch or TensorFlow) to map the synthetic visual frames to optimal steering and throttle outputs. This will likely utilize Reinforcement Learning (RL) to allow the agent to discover the fastest racing line through trial and error within the physics engine.
Resources: PyBullet Quickstart Guide, PyTorch/TensorFlow documentation, OpenCV tutorials, and academic papers on vision-based Reinforcement Learning for autonomous navigation.

## Milestones/Schedule Checklist
{What are the tasks that you need to complete?  Who is going to do them?  When will they be completed?}
- [x] Complete this proposal document.  *Due March 31*
- [x] Define the vehicle URDF, build the track environment, and tune PyBullet physics parameters (gravity, friction).  Target: April 10
- [ ]Implement the virtual camera sensor and establish the loop to pass frames from PyBullet to an external Python array, and pass motor commands back. Target: April 17
- [x] Create progress report.  *Due April 21*
- [ ] design, train, and validate the general-purpose AI model to drive the car autonomously. tune latency and real-world lighting conditions. April 28
- [ ] Create final presentation.  *Due May 5*
- [ ] Refine the model to minimize lap times, pushing the limits of the simulated vehicle's traction and acceleration capabilities. Target: May 10
- [ ] Provide system documentation (README.md).  *Due May 15*


## Measures of Success
Successfully building a stable PyBullet environment where a vehicle can be controlled programmatically via steering and throttle commands.
Establishing a reliable, high-framerate extraction of the simulated camera feed to be used by external scripts.
Successfully training an AI model that shows mathematical learning progress (e.g., an increasing reward curve or decreasing loss) and makes logical driving decisions, even if it cannot perfectly complete a full lap at high speeds.

## progress report
I have successfully created a world and a functioning car that I can manually control, but to finish the room design, I need to add the doors, windows, and desks in the correct locations to mimic 427 Bell. As for the car, I need to adjust the wheel and base sizes. I still need to get the camera working for the donkeycar. I'm not sure I will be able to implement a reinforcement learning model in the simulation software in time, so I am going to pivot to a line-following approach or switch to a prebuilt reinforcement learning model if time runs out, and do the write-up on simulating with PyBullet. 
