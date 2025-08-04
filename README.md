# SubCDM: Collective Decision-Making with a Swarm Subset

This repository contains the code accompanying our paper, which has been deployed on the ARGoS simulator.
The paper has been accepted for presentation at the 2025 IEEE/RSJ International Conference on Intelligent Robots and Systems (IROS).
You can read the preprint here: [https://arxiv.org/abs/2508.00467](https://arxiv.org/abs/2508.00467)

## Running the Code  

### Prerequisites  
Before running the simulations, you need to install [ARGoS](https://github.com/ilpincy/argos3).  

### Compilation  
To compile the project, follow these steps:

1. **Create and enter the build directory**  
   First, create a `build` directory (if it doesn't already exist) and navigate into it:  
   ```sh
   mkdir -p build && cd build
    ```
2. **Configure the build system**  
   Use `cmake` to configure the project and generate the necessary build files:  
   ```sh
   cmake ..
    ```
3. **Compile the project**  
   Run `make` to compile the project using the generated build files:  
   ```sh
   make
    ```
4. **Return to the root directory**  
   After the build is complete, return to the project's root directory.

### Running a Simulation  
To run a simulation, execute the appropriate configuration file:  

- **Leader-based strategy:**  
  ```sh
  argos3 -c experiments/leader_subset.argos
  ```

- **Distributed strategy:**  
  ```sh
  argos3 -c experiments/dist_subset.argos
  ```
  
## Cite Us

If you use this work, please cite:

> Samratul Fuady, Danesh Tarapore, and Mohammad D. Soorati.  
> *SubCDM: Collective Decision-Making with a Swarm Subset*.  
> arXiv preprint 	arXiv:2508.00467, 2025.  
> [https://doi.org/10.48550/arXiv.2508.00467](https://doi.org/10.48550/arXiv.2508.00467)

BibTeX:
```bibtex
@misc{fuady2025subcdm,
      title={SubCDM: Collective Decision-Making with a Swarm Subset}, 
      author={Samratul Fuady and Danesh Tarapore and Mohammad D. Soorati},
      year={2025},
      eprint={2508.00467},
      archivePrefix={arXiv},
      primaryClass={cs.RO},
      url={https://doi.org/10.48550/arXiv.2508.00467}, 
}
  
