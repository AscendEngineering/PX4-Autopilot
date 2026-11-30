/* Constructors and destructors of objects that are made one time at start. The .ramfunc rules take their
 * libraries whole; script.ld reads this list first, so these sections stay in flash. 142 sections, 13114 B.
 * The constructors of value types (matrix, math, uORB subscriptions) are not in the list: they can run in
 * each cycle. tools/check_ramfunc.py proves that each entry exists and is in flash. */
*(.text._ZN26MulticopterPositionControlC2Eb)  /* MulticopterPositionControl::MulticopterPositionControl(bool)  1644 B */
*(.text._ZN15MavlinkReceiverC2ER7Mavlink)  /* MavlinkReceiver::MavlinkReceiver(Mavlink&)  1388 B */
*(.text._ZN22MulticopterRateControlC2Eb)  /* MulticopterRateControl::MulticopterRateControl(bool)  956 B */
*(.text._ZN7sensors10VehicleIMUC2EihhRKN3px411wq_config_tE)  /* sensors::VehicleIMU::VehicleIMU(int, unsigned char, unsigned char, px4::wq_config_t const&)  944 B */
*(.text._ZN5DShotC2Ev)  /* DShot::DShot()  820 B */
*(.text._ZN16ControlAllocatorC2Ev)  /* ControlAllocator::ControlAllocator()  716 B */
*(.text._ZN7sensors22VehicleAngularVelocityC2Ev)  /* sensors::VehicleAngularVelocity::VehicleAngularVelocity()  548 B */
*(.text._ZN8ICM56686C2ERK18I2CSPIDriverConfig)  /* ICM56686::ICM56686(I2CSPIDriverConfig const&)  496 B */
*(.text._ZN12MixingOutputC2EPKchR21OutputModuleInterfaceNS_16SchedulingPolicyEbbh)  /* MixingOutput::MixingOutput(char const*, unsigned char, OutputModuleInterface&, MixingOutput::SchedulingPolicy, bool, bool, unsigned char)  464 B */
*(.text._ZN7sensors19VehicleAccelerationC2Ev)  /* sensors::VehicleAcceleration::VehicleAcceleration()  304 B */
*(.text._ZN16ControlAllocatorD2Ev)  /* ControlAllocator::~ControlAllocator()  228 B */
*(.text._ZN6PWMOutC2Ev)  /* PWMOut::PWMOut()  228 B */
*(.text._ZN17ControlAllocationC2Ev)  /* ControlAllocation::ControlAllocation()  184 B */
*(.text._ZN22MulticopterRateControlD2Ev)  /* MulticopterRateControl::~MulticopterRateControl()  172 B */
*(.text._ZN7sensors10VehicleIMUD2Ev)  /* sensors::VehicleIMU::~VehicleIMU()  160 B */
*(.text._ZN5DShotD2Ev)  /* DShot::~DShot()  152 B */
*(.text._ZN3px49WorkQueueC2ERKNS_11wq_config_tE)  /* px4::WorkQueue::WorkQueue(px4::wq_config_t const&)  128 B */
*(.text._ZN7sensors22VehicleAngularVelocityD2Ev)  /* sensors::VehicleAngularVelocity::~VehicleAngularVelocity()  128 B */
*(.text._ZN8ICM56686D2Ev)  /* ICM56686::~ICM56686()  124 B */
*(.text._ZN12PX4GyroscopeC2Em8Rotationb)  /* PX4Gyroscope::PX4Gyroscope(unsigned long, Rotation, bool)  120 B */
*(.text._ZN16PX4AccelerometerC2Em8Rotationb)  /* PX4Accelerometer::PX4Accelerometer(unsigned long, Rotation, bool)  120 B */
*(.text._ZN18DataValidatorGroupC2Ej)  /* DataValidatorGroup::DataValidatorGroup(unsigned int)  116 B */
*(.text._ZN4uORB7ManagerC2Ev)  /* uORB::Manager::Manager()  104 B */
*(.text._ZN12MixingOutputD2Ev)  /* MixingOutput::~MixingOutput()  96 B */
*(.text._ZN7sensors19VehicleAccelerationD2Ev)  /* sensors::VehicleAcceleration::~VehicleAcceleration()  96 B */
*(.text._ZN6device10SerialImplC2EPKcmNS_12SerialConfig8ByteSizeENS3_6ParityENS3_8StopBitsENS3_11FlowControlE)  /* device::SerialImpl::SerialImpl(char const*, unsigned long, device::SerialConfig::ByteSize, device::SerialConfig::Parity, device::SerialConfig::StopBits, device::SerialConfig::FlowControl)  92 B */
*(.text._ZN6device3SPIC2EhPKcim10spi_mode_em)  /* device::SPI::SPI(unsigned char, char const*, int, unsigned long, spi_mode_e, unsigned long)  88 B */
*(.text._ZN6PWMOutD2Ev)  /* PWMOut::~PWMOut()  76 B */
*(.text._ZN4uORB10DeviceNodeC2E6ORB_IDh)  /* uORB::DeviceNode::DeviceNode(ORB_ID, unsigned char)  74 B */
*(.text._ZN13DataValidatorC2Ev)  /* DataValidator::DataValidator()  72 B */
*(.text._ZN17GainCompression3dC2Ev)  /* GainCompression3d::GainCompression3d()  72 B */
*(.text._ZN12ActuatorTestC2EPK14OutputFunction)  /* ActuatorTest::ActuatorTest(OutputFunction const*)  64 B */
*(.text._ZN3px48WorkItemC2EPKcRKNS_11wq_config_tE)  /* px4::WorkItem::WorkItem(char const*, px4::wq_config_t const&)  64 B */
*(.text._ZN6device3I2CC2EhPKcitm)  /* device::I2C::I2C(unsigned char, char const*, int, unsigned short, unsigned long)  60 B */
*(.text._ZN3px49WorkQueueD2Ev)  /* px4::WorkQueue::~WorkQueue()  58 B */
*(.text._ZN6device3I2CD2Ev)  /* device::I2C::~I2C()  52 B */
*(.text._ZN4uORB10DeviceNodeD2Ev)  /* uORB::DeviceNode::~DeviceNode()  48 B */
*(.text._ZN6device4CDevC2EPKcS2_)  /* device::CDev::CDev(char const*, char const*)  48 B */
*(.text._ZN14DShotTelemetryD2Ev)  /* DShotTelemetry::~DShotTelemetry()  46 B */
*(.text._ZN6device3SPIC2ERK18I2CSPIDriverConfig)  /* device::SPI::SPI(I2CSPIDriverConfig const&)  46 B */
*(.text._ZN30ControlAllocationPseudoInverseC2Ev)  /* ControlAllocationPseudoInverse::ControlAllocationPseudoInverse()  44 B */
*(.text._ZN21OutputModuleInterfaceD2Ev)  /* OutputModuleInterface::~OutputModuleInterface()  40 B */
*(.text._ZN39ControlAllocationSequentialDesaturationD2Ev)  /* ControlAllocationSequentialDesaturation::~ControlAllocationSequentialDesaturation()  40 B */
*(.text._ZN6device3I2CC2ERK18I2CSPIDriverConfig)  /* device::I2C::I2C(I2CSPIDriverConfig const&)  40 B */
*(.text._ZN6device4CDevD2Ev)  /* device::CDev::~CDev()  36 B */
*(.text._ZN12PX4GyroscopeC2Em8Rotation)  /* PX4Gyroscope::PX4Gyroscope(unsigned long, Rotation)  34 B */
*(.text._ZN12PX4GyroscopeD2Ev)  /* PX4Gyroscope::~PX4Gyroscope()  34 B */
*(.text._ZN16PX4AccelerometerC2Em8Rotation)  /* PX4Accelerometer::PX4Accelerometer(unsigned long, Rotation)  34 B */
*(.text._ZN16PX4AccelerometerD2Ev)  /* PX4Accelerometer::~PX4Accelerometer()  34 B */
*(.text._ZN3px417ScheduledWorkItemC2EPKcRKNS_11wq_config_tE)  /* px4::ScheduledWorkItem::ScheduledWorkItem(char const*, px4::wq_config_t const&)  32 B */
*(.text._ZN3px417ScheduledWorkItemD2Ev)  /* px4::ScheduledWorkItem::~ScheduledWorkItem()  32 B */
*(.text._ZN4cdev4CDevC2EPKc)  /* cdev::CDev::CDev(char const*)  32 B */
*(.text._ZN4cdev4CDevD2Ev)  /* cdev::CDev::~CDev()  32 B */
*(.text._ZN12AM32SettingsC2Ei)  /* AM32Settings::AM32Settings(int)  28 B */
*(.text._ZN12I2CSPIDriverI8ICM56686ED2Ev)  /* I2CSPIDriver<ICM56686>::~I2CSPIDriver()  28 B */
*(.text._ZN6device3SPID2Ev)  /* device::SPI::~SPI()  28 B */
*(.text._ZN12I2CSPIDriverI8ICM56686ED0Ev)  /* I2CSPIDriver<ICM56686>::~I2CSPIDriver()  24 B */
*(.text._ZN14FunctionGimbalD2Ev)  /* FunctionGimbal::~FunctionGimbal()  24 B */
*(.text._ZN14FunctionMotorsD2Ev)  /* FunctionMotors::~FunctionMotors()  24 B */
*(.text._ZN14FunctionServosD2Ev)  /* FunctionServos::~FunctionServos()  24 B */
*(.text._ZN15FunctionGripperD2Ev)  /* FunctionGripper::~FunctionGripper()  24 B */
*(.text._ZN16FunctionManualRCD2Ev)  /* FunctionManualRC::~FunctionManualRC()  24 B */
*(.text._ZN18FunctionICEControlD2Ev)  /* FunctionICEControl::~FunctionICEControl()  24 B */
*(.text._ZN19FunctionActuatorSetD2Ev)  /* FunctionActuatorSet::~FunctionActuatorSet()  24 B */
*(.text._ZN19FunctionLandingGearD2Ev)  /* FunctionLandingGear::~FunctionLandingGear()  24 B */
*(.text._ZN21OutputModuleInterfaceD0Ev)  /* OutputModuleInterface::~OutputModuleInterface()  24 B */
*(.text._ZN24FunctionLandingGearWheelD2Ev)  /* FunctionLandingGearWheel::~FunctionLandingGearWheel()  24 B */
*(.text._ZN39ControlAllocationSequentialDesaturationD0Ev)  /* ControlAllocationSequentialDesaturation::~ControlAllocationSequentialDesaturation()  24 B */
*(.text._ZN4uORB7ManagerD2Ev)  /* uORB::Manager::~Manager()  24 B */
*(.text._ZN6device10SerialImplD2Ev)  /* device::SerialImpl::~SerialImpl()  24 B */
*(.text._ZN6device4CDevD0Ev)  /* device::CDev::~CDev()  24 B */
*(.text._ZN18DataValidatorGroupD2Ev)  /* DataValidatorGroup::~DataValidatorGroup()  22 B */
*(.text._ZN3px48WorkItemD2Ev)  /* px4::WorkItem::~WorkItem()  20 B */
*(.text._ZN12MixingOutputD0Ev)  /* MixingOutput::~MixingOutput()  18 B */
*(.text._ZN14FunctionGimbalD0Ev)  /* FunctionGimbal::~FunctionGimbal()  18 B */
*(.text._ZN14FunctionMotorsD0Ev)  /* FunctionMotors::~FunctionMotors()  18 B */
*(.text._ZN14FunctionServosD0Ev)  /* FunctionServos::~FunctionServos()  18 B */
*(.text._ZN15FunctionGripperD0Ev)  /* FunctionGripper::~FunctionGripper()  18 B */
*(.text._ZN16ControlAllocatorD0Ev)  /* ControlAllocator::~ControlAllocator()  18 B */
*(.text._ZN16FunctionManualRCD0Ev)  /* FunctionManualRC::~FunctionManualRC()  18 B */
*(.text._ZN18FunctionICEControlD0Ev)  /* FunctionICEControl::~FunctionICEControl()  18 B */
*(.text._ZN19FunctionActuatorSetD0Ev)  /* FunctionActuatorSet::~FunctionActuatorSet()  18 B */
*(.text._ZN19FunctionLandingGearD0Ev)  /* FunctionLandingGear::~FunctionLandingGear()  18 B */
*(.text._ZN22MulticopterRateControlD0Ev)  /* MulticopterRateControl::~MulticopterRateControl()  18 B */
*(.text._ZN24FunctionLandingGearWheelD0Ev)  /* FunctionLandingGearWheel::~FunctionLandingGearWheel()  18 B */
*(.text._ZN4cdev4CDevD0Ev)  /* cdev::CDev::~CDev()  18 B */
*(.text._ZN4uORB7ManagerD0Ev)  /* uORB::Manager::~Manager()  18 B */
*(.text._ZN5DShotD0Ev)  /* DShot::~DShot()  18 B */
*(.text._ZN6PWMOutD0Ev)  /* PWMOut::~PWMOut()  18 B */
*(.text._ZN6device10SerialImplD0Ev)  /* device::SerialImpl::~SerialImpl()  18 B */
*(.text._ZN6device3I2CD0Ev)  /* device::I2C::~I2C()  18 B */
*(.text._ZN6device3SPID0Ev)  /* device::SPI::~SPI()  18 B */
*(.text._ZN7sensors10VehicleIMUD0Ev)  /* sensors::VehicleIMU::~VehicleIMU()  18 B */
*(.text._ZN7sensors19VehicleAccelerationD0Ev)  /* sensors::VehicleAcceleration::~VehicleAcceleration()  18 B */
*(.text._ZN7sensors22VehicleAngularVelocityD0Ev)  /* sensors::VehicleAngularVelocity::~VehicleAngularVelocity()  18 B */
*(.text._ZN8ICM56686D0Ev)  /* ICM56686::~ICM56686()  18 B */
*(.text._ZN10ModuleBaseD0Ev)  /* ModuleBase::~ModuleBase()  12 B */
*(.text._ZN12AM32SettingsD0Ev)  /* AM32Settings::~AM32Settings()  12 B */
*(.text._ZN17FunctionParachuteD0Ev)  /* FunctionParachute::~FunctionParachute()  12 B */
*(.text._ZN19FunctionConstantMaxD0Ev)  /* FunctionConstantMax::~FunctionConstantMax()  12 B */
*(.text._ZN19FunctionConstantMinD0Ev)  /* FunctionConstantMin::~FunctionConstantMin()  12 B */
*(.text._ZN30ControlAllocationPseudoInverseD0Ev)  /* ControlAllocationPseudoInverse::~ControlAllocationPseudoInverse()  12 B */
*(.text._ZN6device6DeviceD0Ev)  /* device::Device::~Device()  12 B */
*(.text._ZThn144_N8ICM56686D0Ev)  /* non-virtual thunk to ICM56686::~ICM56686()  8 B */
*(.text._ZThn144_N8ICM56686D1Ev)  /* non-virtual thunk to ICM56686::~ICM56686()  8 B */
*(.text._ZThn16_N7sensors10VehicleIMUD0Ev)  /* non-virtual thunk to sensors::VehicleIMU::~VehicleIMU()  8 B */
*(.text._ZThn16_N7sensors10VehicleIMUD1Ev)  /* non-virtual thunk to sensors::VehicleIMU::~VehicleIMU()  8 B */
*(.text._ZThn16_N7sensors19VehicleAccelerationD0Ev)  /* non-virtual thunk to sensors::VehicleAcceleration::~VehicleAcceleration()  8 B */
*(.text._ZThn16_N7sensors19VehicleAccelerationD1Ev)  /* non-virtual thunk to sensors::VehicleAcceleration::~VehicleAcceleration()  8 B */
*(.text._ZThn16_N7sensors22VehicleAngularVelocityD0Ev)  /* non-virtual thunk to sensors::VehicleAngularVelocity::~VehicleAngularVelocity()  8 B */
*(.text._ZThn16_N7sensors22VehicleAngularVelocityD1Ev)  /* non-virtual thunk to sensors::VehicleAngularVelocity::~VehicleAngularVelocity()  8 B */
*(.text._ZThn20_N6device3I2CD0Ev)  /* non-virtual thunk to device::I2C::~I2C()  8 B */
*(.text._ZThn20_N6device3I2CD1Ev)  /* non-virtual thunk to device::I2C::~I2C()  8 B */
*(.text._ZThn20_N6device3SPID0Ev)  /* non-virtual thunk to device::SPI::~SPI()  8 B */
*(.text._ZThn20_N6device3SPID1Ev)  /* non-virtual thunk to device::SPI::~SPI()  8 B */
*(.text._ZThn20_N8ICM56686D0Ev)  /* non-virtual thunk to ICM56686::~ICM56686()  8 B */
*(.text._ZThn20_N8ICM56686D1Ev)  /* non-virtual thunk to ICM56686::~ICM56686()  8 B */
*(.text._ZThn24_N16ControlAllocatorD0Ev)  /* non-virtual thunk to ControlAllocator::~ControlAllocator()  8 B */
*(.text._ZThn24_N16ControlAllocatorD1Ev)  /* non-virtual thunk to ControlAllocator::~ControlAllocator()  8 B */
*(.text._ZThn24_N22MulticopterRateControlD0Ev)  /* non-virtual thunk to MulticopterRateControl::~MulticopterRateControl()  8 B */
*(.text._ZThn24_N22MulticopterRateControlD1Ev)  /* non-virtual thunk to MulticopterRateControl::~MulticopterRateControl()  8 B */
*(.text._ZThn72_N8ICM56686D0Ev)  /* non-virtual thunk to ICM56686::~ICM56686()  8 B */
*(.text._ZThn72_N8ICM56686D1Ev)  /* non-virtual thunk to ICM56686::~ICM56686()  8 B */
*(.text._ZThn80_N5DShotD0Ev)  /* non-virtual thunk to DShot::~DShot()  8 B */
*(.text._ZThn80_N5DShotD1Ev)  /* non-virtual thunk to DShot::~DShot()  8 B */
*(.text._ZThn80_N6PWMOutD0Ev)  /* non-virtual thunk to PWMOut::~PWMOut()  8 B */
*(.text._ZThn80_N6PWMOutD1Ev)  /* non-virtual thunk to PWMOut::~PWMOut()  8 B */
*(.text._ZThn8_N16ControlAllocatorD0Ev)  /* non-virtual thunk to ControlAllocator::~ControlAllocator()  8 B */
*(.text._ZThn8_N16ControlAllocatorD1Ev)  /* non-virtual thunk to ControlAllocator::~ControlAllocator()  8 B */
*(.text._ZThn8_N22MulticopterRateControlD0Ev)  /* non-virtual thunk to MulticopterRateControl::~MulticopterRateControl()  8 B */
*(.text._ZThn8_N22MulticopterRateControlD1Ev)  /* non-virtual thunk to MulticopterRateControl::~MulticopterRateControl()  8 B */
*(.text._ZThn8_N5DShotD0Ev)  /* non-virtual thunk to DShot::~DShot()  8 B */
*(.text._ZThn8_N5DShotD1Ev)  /* non-virtual thunk to DShot::~DShot()  8 B */
*(.text._ZThn8_N6PWMOutD0Ev)  /* non-virtual thunk to PWMOut::~PWMOut()  8 B */
*(.text._ZThn8_N6PWMOutD1Ev)  /* non-virtual thunk to PWMOut::~PWMOut()  8 B */
*(.text._ZN10ModuleBaseD2Ev)  /* ModuleBase::~ModuleBase()  2 B */
*(.text._ZN12AM32SettingsD2Ev)  /* AM32Settings::~AM32Settings()  2 B */
*(.text._ZN17FunctionParachuteD2Ev)  /* FunctionParachute::~FunctionParachute()  2 B */
*(.text._ZN19FunctionConstantMaxD2Ev)  /* FunctionConstantMax::~FunctionConstantMax()  2 B */
*(.text._ZN19FunctionConstantMinD2Ev)  /* FunctionConstantMin::~FunctionConstantMin()  2 B */
*(.text._ZN30ControlAllocationPseudoInverseD2Ev)  /* ControlAllocationPseudoInverse::~ControlAllocationPseudoInverse()  2 B */
*(.text._ZN6device6DeviceD2Ev)  /* device::Device::~Device()  2 B */
