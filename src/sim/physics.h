#ifndef PHYSICS_H
#define PHYSICS_H

#include "state.h"
#include "util/SampleCurve.h"

namespace SimITL{
  class Physics{
    public:
      Physics() = default;
      ~Physics() = default;

      /**
       * \brief Check if SimState was set.
       * \return True if SimState was set, false otherwise.
       */
      bool checkSimState();

      /**
       * \brief Sets the sim-wide state, which is shared across all components.
       * \param[in,out] state The state of the sim that is updated and accessed per simulation step, 
       * from various components.
       */
      void setSimState(SimState* state);

      /**
       * \brief Sets the initally received state of the simulation.
       * \param[in] state The inital state, received from the game client, to init the sim.
       */
      void initState(const StateInit& state);

      /**
       * \brief Restores battery capacity and resets motor temperatures and fault status.
       */
      void repair();

      /**
       * \brief Resets linear/angular velocities, acceleration, and ESC PWM delay buffers.
       */
      void reset();

      /**
       * \brief Process the state update, and stages it for update calls.
       * \param[in] state The state update received from the game client.
       */
      void updateState(const StateInput& state);

      /**
       * \brief Updates the gyro input for bf. Includes noise from various sources.
       * Has to be executed before the bf scheduler is run to process new input!
       * \param[in] dt The delta time in seconds.
       */
      void updateGyro(double dt);

      /**
       * \brief Updates motor outputs, physics, battery state 
       * and prepares the update packet for the game client.
       * \param[in] dt The delta time in seconds.
       */
      void updatePhysics(double dt);

    private:

      void updateRotation(double dt, StateInput& state);

      float motorCurrent(float volts, float kV);
      float motorTorque(float volts, float rpm, float kV, float R, float lossTorque);
      float propThrust(float rpm, float vel);
      float propTorque(float rpm, float vel);

      // Derived motor electrical parameters (precomputed from StateInit).
      struct MotorResistance {
        float stator;
        float total;
      };
      void initMotorElectricalParams();
      MotorResistance motorResistanceAtTemp(int motorIndex, float tempC) const;
      float eddyCoreLossTorque(int motorIndex, float rpm) const;
      float escEffectiveDuty(int motorIndex, float pwm) const;

      // Derived rotor aerodynamics (no heap allocs, precomputed from StateInit)
      void initRotorAeroParams();
      float propInducedVel(float rpm) const;
      float motorWakeInflow(int motorIndex, const vec3& localVPerp, float vPerpSpeed, float signedInflow, float leadingInducedVel) const;
      float propWindmillDrag(float rpm, float signedInflow) const;
      vec3  propHorizontalDrag(float rpm, float signedInflow, const vec3& vPerp) const;

      vec3 drainContactAcceleration(double dt);

      void updateBat(double dt);
      float shiftedPhase(const double dt, float hz, float phase);
      mat3 motorNoise(const double dt, MotorState& motorState);
      void updateGyroNoise(const StateInput& state, vec3& angularNoise);
      void updateMotorNoise(const double dt, const StateInput& state, vec3& angularNoise);

      float calculateMotors(double dt,
                            StateInput& state,
                            std::array<MotorState, 4>& motors);

      vec3 calculatePhysics(double dt,
                            StateInput& state,
                            const std::array<MotorState, 4>& motors,
                            float motorsTorque);

      SimState* mSimState = nullptr;

      // Cached rotor geometry derived once in initState() from quadMotorPos & propThrustFactor
      float mPropRadius       = 0.06f;
      float mPropDiskArea     = 0.0113f;
      float mMaxInducedVel    = 25.0f;
      float mMotorArmRadiusXZ = 0.095f;

      // Cached cold motor electrical parameters derived once in initState().
      std::array<float, 4> mMotorColdStatorR{0.08f, 0.08f, 0.08f, 0.08f};
      std::array<float, 4> mMotorOverheadR{0.05f, 0.05f, 0.05f, 0.05f};
      std::array<float, 4> mMotorKm{0.006f, 0.006f, 0.006f, 0.006f};
      std::array<float, 4> mMotorEscDutyBoost{0.06f, 0.06f, 0.06f, 0.06f};

      // Accumulated world-frame velocity impulses from host contact corrections.
      vec3 mContactVelocityResidual{0.0f, 0.0f, 0.0f};
      // True after SimITL adopts an initial rotation matrix from the host.
      bool mHasRotation = false;

      // Internal per-motor PWM transport delay buffer (kept private to Physics so MotorState stays clean)
      struct PwmDelayBuffer {
        static constexpr size_t kCapacity = 64;
        std::array<float, kCapacity> samples{};
        size_t head = 0;
        size_t count = 0;
        void clear() { head = 0; count = 0; }
      };
      std::array<PwmDelayBuffer, 4> mPwmDelay{};

      SampleCurve mBatVoltageCurve{{
        {-0.06, 4.4  }, //allows overcharge
        {0.0,   4.2  }, 
        {0.1,  4.05 }, 
        {0.2,  3.97 }, 
        {0.50,  3.85 },
        {0.60,  3.7  },
        {0.85,  3.63  },
        {1.0,   3.49 },
        {1.015,  3.4  },
        {1.03,  3.3  },
        {1.06,  3.0  },
        {1.08,  0.0  }
      }};

  };
}

#endif // PHYSICS_H