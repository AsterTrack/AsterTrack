/**
AsterTrack Optical Tracking System
Copyright (C) 2026 Seneral <seneral@seneral.dev> and contributors

This program is free software: you can redistribute it and/or modify
it under the terms of the GNU General Public License as published by
the Free Software Foundation, specifically version 3.

This program is distributed in the hope that it will be useful,
but WITHOUT ANY WARRANTY; without even the implied warranty of
MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE. See the
GNU General Public License for more details.

You should have received a copy of the GNU General Public License
along with this program. If not, see <https://www.gnu.org/licenses/>.
*/

#ifndef PIPELINE_H
#define PIPELINE_H

#include "record.hpp"
#include "signals.hpp" // Signals to Server

#include "pipeline/parameters.hpp"

#include "calib/camera_system.hpp" // CameraSystemCalibration
#include "calib/optimisation.hpp" // OptimisationOptions, CameraErrorMaps

#include "point/parameters.hpp" // SequenceParameters
#include "point/sequence_data.hpp" // SequenceData
#include "point/triangulation.hpp" // TriangulatedPoint

#include "target/target.hpp" // TargetCalibration3D

#include "tracking/tracking.hpp" // TrackedTarget, DormantTarget, IMUMarker, OrphanedIMU

#include "calib_point/parameters.hpp" // PointCalibParameters
#include "calib_point/calibration_room.hpp" // StaticPointSamples
#include "calib_target/parameters.hpp" // TargetCalibParameters
#include "calib_target/aquisition.hpp" // TargetViewAquisition
#include "calib_target/assembly.hpp" // TargetView, TargetAssemblyStage, TargetAssemblyStageID

#include "sideline/simulation.hpp"

#include "util/blocked_vector.hpp"
#include "util/eigendef.hpp"
#include "util/synchronised.hpp"
#include "util/threading.hpp"

#include <vector>
#include <list>

/**
 * Main processing pipeline for tracking and calibration
 * Currently split in explicit phases, might be organically merged in the future
 */


/* Structures */


enum PipelinePhase
{
	PHASE_Idle,
	PHASE_Automatic,
	PHASE_Calibration_Point,
	PHASE_Calibration_Target,
	PHASE_Tracking
};

/**
 * Host-side state of a TrackingCamera
 */
struct CameraPipeline
{
	CameraID id = CAMERA_ID_NONE;
	int index = -1;
	bool disabled = false;
	CameraCalib calib = {};
	CameraCalib calibRoom = {};
	CameraCalib calibBackup = {}; // To undo certain operations
	CameraMode mode = {};

	// Error data of calibration
	std::atomic<bool> errorVisDirty = { false };
	SynchronisedS<CameraErrorMaps> errorVis = {};
	OptErrorRes errorStats;

	// Ground-truth data generated in simulation mode
	struct {
		CameraCalib calib = {};
	} simulation = {};

	CameraPipeline() {}
	CameraPipeline(CameraID ID, int Index) : id(ID), index(Index) {}
};

/**
 * State of algorithms of different phases
 */
struct PipelineState
{
	// Grants exclusive access to pipeline data involved in frame processing
	mutable std::timed_mutex processingMutex;

	// Phase describing which parts of the pipeline are active
	// In the future, this should be controlled by hints (e.g. automatically start calibrating unknown point clusters)
	std::atomic<enum PipelinePhase> phase = PHASE_Idle;

	// Cameras
	typedef std::vector<std::shared_ptr<CameraPipeline>> CameraList;
	SynchronisedS<CameraList> cameras; // Synchronised protects both list (together with deviceMutex) and calibs 
	inline std::vector<CameraCalib> getCalibs() const
	{
		auto camera_lock = cameras.contextualRLock();
		std::vector<CameraCalib> calibs(camera_lock->size());
		for (auto &camera : *camera_lock)
			calibs[camera->index] = camera->calib;
		return calibs;
	}

	// Management of calibration of the camera system as a whole
	SynchronisedS<CameraSystemCalibration> calibration;

	// Record of frames (input and tracking) and IMU data
	// TODO: Periodically cull record to free ancient FrameRecords and IMU samples
	// Various calibration routines might need access to older frame records in the queue
	// So targetViews and all of TargetAssembly needs to be respected and/or similarly managed
	// Same for obsDatabase if there is any expectation of e.g. being able to access the blob value of any one sample
	// Recent ones might still be referenced for rendering and detection
	// Culling can be achieved for both frames and IMU samples with cull_front+delete_culled
	TrackingRecord record = {};
	std::atomic<OptFrameNum> frameNum = -1; // The latest fully processed frame

	// Recorded 2D sequences, used for both point calib and target calib
	bool recordSequences = true;
	SynchronisedS<SequenceData> seqDatabase = {};
	SequenceParameters sequenceParams = {}; // Parameters for 2D sequence algorithm

	// Shared database of observations (both points and targets) for continuous optimisation and related algorithms
	// TODO: Clear up seqDatabase and obsDatabase relation for initial point calib and future continuous calib
	// Point calibration currently only replaces obsDatabase whenever a thread is instructed, reading from seqDatabase
	// Potentially get continuous calib to iteratively add data from seqDatabase to obsDatabase and then always use that as data source?
	Synchronised<ObsData> obsDatabase;

	// Params for tracking and related algorithms
	TrackingParameters params = {};

	// Tracking pipeline state
	struct
	{
		// Trackers (dormant & tracked)
		std::list<TrackedTarget> trackedTargets;
		std::list<DormantTarget> dormantTargets;
		// Virtual trackers composed of and interfacing with tracked objects
		std::list<VirtualTracker> virtualTrackers;
		// Tracked markers (intertial & transient)
		std::list<InertialMarker> inertialMarkers;
		std::list<TransientMarker> transientMarkers;
		// IMUs not assigned to a tracker or marker
		std::list<OrphanedIMU> orphanedIMUs;
		// Currently triangulated points
		std::vector<TriangulatedPoint> triangulations3D, lastTriangulations3D;
		// Asynchronous Detections
		bool asyncDetection;
		int asyncDetectTargetID = 0;
		std::stop_source asyncDetectionStop, syncDetectionStop;
		// Add information which cluster async detection handles to interrupt it should that cluster disappear or be detected
		// Currently we only check for which target ID is being attempted to be detected, to abort when that target has been found 
		uint32_t ongoingMarkerID = 1;
		OptFrameNum lastTrackedFrame;
	} tracking = {};

	struct
	{
		// All currently ongoing tracker<->inertial calibrations
		Synchronised<std::map<int, TrackerInertialCalibRef>> trackerInertialCalibs;
	} imuCalib;

	// Point calibration state
	struct RoomCalib
	{
		std::vector<StaticPointSamples<double>> floorPoints;
		float distance12 = 1.0f; // In m
	};
	struct PointCalibState
	{
		int numSteps = 0;
		OptErrorStats errors = {};
		OptStopCode lastStopCode;
		bool complete = false;
	};
	struct
	{
		PointCalibParameters params;
		// Calibration State (both reconstruction and optimisation)
		bool planned;
		std::shared_ptr<ThreadControl> control;
		struct
		{
			int typeFlags;
			OptimisationOptions options = OptimisationOptions::Cameras(true, true, false);
			int maxSteps = 20;
		} settings = {};
		std::shared_ptr<PointCalibState> state = std::make_shared<PipelineState::PointCalibState>();
		// Room parameters
		Synchronised<RoomCalib> room;
		struct
		{ // TODO: Add Synchronised?
			bool knownGoodScale; // TODO: Validate over time by multi-camera tracking with pre-calibrated targets
			bool knownGoodFloor; // TODO: Validate over time with IMUs
			std::optional<ErrorMessage> lastTransferError;
			int lastTransferSuccess = -1; // Success of last transfer, and how much current calib reflects the above state
			// Transfer may succeed with known unchanged cameras (2), with cameras mounted in the same place (1), or fail (0)
			std::map<int,float> unchangedCameras; // If last transfer succeeded, list cameras that were deemed unchanged, with accompanying error (0-2)
		} roomState = {};
	} pointCalib = {};

	// Target calibration state
	struct TargetAssemblyState
	{
		std::string currentStage;
		bool optimising = false;
		int numSteps = 0, maxSteps = 0;
		OptErrorRes errors = {}; // Errors after last proper oprimisation
	};
	struct TargetOptimisationState
	{
		int targetID;
		int numSteps = 0, maxSteps = 5;
		ThreadControl control = {};
	};
	struct
	{
		TargetCalibParameters params;
		// State for heuristic target view aquisition
		Synchronised<TargetViewAquisition> aquisition;
		// Acquired target views and their reconstruction
		Synchronised<std::vector<std::shared_ptr<TargetView>>> views;
		// State and stages of assembly of views into final target
		std::shared_ptr<TargetView> baseView = nullptr;
		std::shared_ptr<TargetView> nextView = nullptr;
		struct
		{
			bool planned;
			std::shared_ptr<ThreadControl> control;
			struct
			{
				bool followAlgorithm = true;
				// If not, follow custom instructions & parameters
				std::vector<TargetAssemblyStageID> instructions;
				int maxSteps;
				float tolerances;
			} settings = {};
			std::shared_ptr<TargetAssemblyState> state;
		} assembly = {};
		Synchronised<std::vector<std::shared_ptr<TargetAssemblyStage>>> assemblyStages;
		int assignedTrackerID = 0;
		// Continuous target optimisation routines
		Synchronised<std::vector<std::shared_ptr<TargetOptimisationState>>> targetOptimisations;
		int optPlannedForTargetID = 0;
	} targetCalib = {};

	// Simulation state
	bool isSimulationMode;
	SynchronisedS<SimulationState> simulation = {};
	TrackingRecord simulated = {};
	std::shared_ptr<FrameRecord> curSimulated;
	std::vector<int> simPointIDMap;
};


/* Functions */

// Init/Reset pipeline
void InitPipelineStreaming(PipelineState &pipeline);
void ResetPipelineStreaming(PipelineState &pipeline);
void ResetPipelineState(PipelineState &pipeline);
void ResetPipelineData(PipelineState &pipeline);

// Calibration
void InitPointCalibration(PipelineState &pipeline);
void ResetPointCalibration(PipelineState &pipeline);
void UpdatePointCalibrationStatus(PipelineState &pipeline);
void UpdatePointCalibration(PipelineState &pipeline, std::vector<CameraPipeline*> &cameras, std::shared_ptr<FrameRecord> &frame);

// Target Calibration
void InitTargetCalibration(PipelineState &pipeline);
void ResetTargetCalibration(PipelineState &pipeline);
void UpdateTargetCalibrationStatus(PipelineState &pipeline);
void UpdateTargetCalibration(PipelineState &pipeline, std::vector<CameraPipeline*> &cameras, unsigned int frameNum);

// General Tracking
void InitTrackingPipeline(PipelineState &pipeline);
void ResetTrackingPipeline(PipelineState &pipeline);
void UpdateTrackingPipeline(PipelineState &pipeline, std::vector<CameraPipeline*> &cameras, std::shared_ptr<FrameRecord> &frame, bool trackTargets);

/**
 * Handles a new frame and returns it once processed
 */
void ProcessFrame(PipelineState &pipeline, std::shared_ptr<FrameRecord> newFrame);

void PreprocessCameraData(const CameraCalib &calib, CameraFrameRecord &record, const PreprocessingParameters &params);

/**
 * Updates status of e.g. calibration background tasks in the absence of new frames
 */
void UpdatePipelineStatus(PipelineState &pipeline);

/* For simulation/replay to jump to a specific frame - caller has to make sure no more queued frames will be processed */
void AdoptFrameRecordState(PipelineState &pipeline, const FrameRecord &frameRecord);

/* For simulation/replay to update past filter behaviour with new settings for testing */
void RetroactivelySimulateFilter(PipelineState &pipeline, std::size_t frameStart, std::size_t frameEnd);

/* For simulation/replay to update past mistrust behaviour with new settings for testing */
void RetroactivelySimulateMistrust(PipelineState &pipeline, std::size_t frameStart, std::size_t frameEnd);

/**
 * Setup and update tracked markers/targets and their associations to IMUs
 */

/* Remove a tracked target from consideration for tracking */
void RemoveTrackedTarget(PipelineState &pipeline, int ID);

/* Add or update a tracked target with given config */
void SetTrackedTarget(PipelineState &pipeline, int ID, std::string label, TargetCalibration3D calib, TargetDetectionConfig detectionConfig);

/* Remove a tracked marker from consideration for tracking */
void RemoveTrackedMarker(PipelineState &pipeline, int ID);

/* Add or update a tracked marker with given config */
void SetTrackedMarker(PipelineState &pipeline, int ID, std::string label, float size);

/* Remove a virtual tracker from consideration for tracking */
void RemoveVirtualTracker(PipelineState &pipeline, int ID);

/* Add or update a virtual tracker with given config */
void SetVirtualTracker(PipelineState &pipeline, int ID, std::string label, TrackerVirtualConfig config);

/* Associate the IMU to a tracker with given calibration, clearing it's orphaned status */
bool AssociateIMU(PipelineState &pipeline, std::shared_ptr<IMU> &imu, int trackerID, IMUCalib calib);

/* Disassociate and orphan any IMU associated with the given tracker */
void DisassociateIMU(PipelineState &pipeline, int trackerID);

/* Disassociate IMU from any tracker and add as orphaned IMU */
void OrphanIMU(PipelineState &pipeline, std::shared_ptr<IMU> &imu);


/* General functions */

/**
 * Updates pipeline cameras with given calibrations
 * Optionally copies an existing room calibration from current camera calibrations into the given new calibrations (updating them in the process).
 * This will try to identify at least two cameras that have not changed between the current calibration and this one.
 */
void AdoptNewCalibrations(PipelineState &pipeline, PipelineState::CameraList &cameras, std::vector<CameraCalib> &calibs, bool isLoadOrRoomCalib = false);

/**
 * Log the parameters and inferred properties of the camera calibrations
 */
void DebugSpecificCameraParameters(const std::vector<CameraCalib> &calibs, const std::vector<CameraMode> &modes);

/**
 * Log the parameters and inferred properties of the camera calibrations
 */
void DebugCameraParameters(const std::vector<CameraCalib> &calibs);

/**
 * Update the error maps for visualisation across each camera frame
 */
void UpdateErrorMaps(PipelineState &pipeline, const ObsData &data, const std::vector<CameraCalib> &cameras);

void UpdateErrorFromObservations(PipelineState &pipeline, bool errorMaps = true, bool logging = true);

void UpdateCalibrationRelations(CameraSystemCalibration &calibration, const SequenceParameters &params, const PipelineState::CameraList &cameras, const ObsData &observations);

void UpdateCalibrationRelations(CameraSystemCalibration &calibration, const SequenceParameters &params, const PipelineState::CameraList &cameras, const SequenceData &sequences);

void UpdateCalibrationRelations(CameraSystemCalibration &calibration, const SequenceParameters &params, const PipelineState::CameraList &cameras, const SequenceData &sequences, int camIndex);

void AssumeCalibrationsValid(CameraSystemCalibration &calibration, const SequenceParameters &params, const PipelineState::CameraList &cameras, OptFrameNum frame);

/**
 * Determine affine transformation between current calibration and ground truth from simulation setup
 * and apply it to be able to compare to ground truth
 * Returns remaining errors (positional in mm, angular in degrees)
 */
std::pair<CVScalar,CVScalar> AlignWithGT(const PipelineState::CameraList &cameras, std::vector<CameraCalib> &calibs);

#endif // PIPELINE_H