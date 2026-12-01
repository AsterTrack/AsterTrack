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

#ifndef UI_H
#define UI_H

/**
 * Shared between all ui compile units, not a header for external use
 */

#include "server/server.hpp"

#ifndef IMGUI_DEFINE_MATH_OPERATORS
#define IMGUI_DEFINE_MATH_OPERATORS
#include "imgui.h"
#endif
#include "imgui/imgui_internal.h"
#include "imgui/imgui_custom.hpp"
#include "../resources/fonts/IconsLineAwesome.h"
#include "imgui/misc/cpp/imgui_stdlib.h"

#include "gl/visualisation.hpp"

#include "util/eigenutil.hpp"
#include "util/util.hpp" // TimePoint_t
#include "util/blocked_vector.hpp"
#include "util/synchronised.hpp"
#include "util/memory.hpp"
#include "util/log.hpp"

#include <map>
#include <set>

// Forward-declared opaque structs
struct TrackingCameraState; // device/tracking_camera.hpp
struct TrackingControllerState; // device/tracking_controller.hpp
struct CameraConfig; // config.hpp
struct TargetViewSequence; // insights.hpp
struct Marker2DSequence; // insights.hpp
struct TrackingControllerEventSequence; // insights.hpp
struct TargetView; // calib_target/assembly.hpp
struct TargetAssemblyStage; // calib_target/assembly.hpp
struct ObsTarget; // calib/obs_data.hpp
struct ObsTargetFrame; // calib/obs_data.hpp
struct SequenceData; // point/sequence_data.hpp
struct VisFrameLock; // ui/system/vis.hpp
struct VisTargetLock; // ui/system/vis.hpp
struct Color; // gl/visualisation.hpp
struct GLFWwindow; // GLFW/glfw3.h
struct TrackerInertialCalibration; // tracking/inertial.hpp
using TrackerInertialCalibRef = std::shared_ptr<Synchronised<TrackerInertialCalibration>>;
// Defined later
struct CameraView;
struct InterfaceState;

extern InterfaceState *InterfaceInstance;
static inline InterfaceState &GetUI() { return *InterfaceInstance; }

struct IconSet
{
	ImTextureID frame_wireless, frame_hdmi, visual, mode;
	ImTextureID orbit, detach, vdots;
	ImTextureID controller, camera;
	ImTextureID imu_calib, imu_track, imu_lost;
	// Wireless config
	ImTextureID config_disabled;
	ImTextureID wireless, ssh, server, rtdata;
};

struct InterfaceWindow
{
	std::string title;
	ImGuiID id;
	bool open;
	bool alwaysUpdate;
	void (InterfaceState::*updateWindow)(InterfaceWindow&);

	InterfaceWindow() {}
	InterfaceWindow(const char* Title, void (InterfaceState::*UpdateWindow)(InterfaceWindow&), bool Open = false, bool alwaysUpdate = true)
		: title(Title), id(ImHashStr(Title)), updateWindow(UpdateWindow), open(Open), alwaysUpdate(alwaysUpdate) {}
};

enum InterfaceWindows
{
	WIN_CAMERA_VIEWS,
	WIN_3D_VIEW,
	WIN_VISUALISATION,

	WIN_PIPELINE,
	WIN_CONTROL,

	WIN_LOGGING,
	WIN_INSIGHTS,

	WIN_TRACKERS,
	WIN_CAMERA_CONFIGS,
	WIN_INTEGRATIONS,

	WIN_DEVICES,
	WIN_WIRELESS,

	WIN_SEQUENCE_PARAMS,
	WIN_POINT_CALIB_PARAMS,
	WIN_TARGET_CALIB_PARAMS,
	WIN_TRACKING_PARAMS,
	WIN_PIPELINE_PARAMS,
	WIN_SIMULATION_PARAMS,

	WIN_LENS_SELECTION_TOOL,
	WIN_TESTING_TOOL,
	WIN_PRODUCTION_TOOL,

	WIN_STYLE_EDITOR,
	WIN_IMGUI_DEMO,
	WIN_IMPLOT_DEMO,
	INTERFACE_WINDOWS_MAX
};

struct VisualisationState
{
	VisFrameLock lockVisFrame(const PipelineState &pipeline, bool focusTarget = true, bool focusFrame = true, int focusCamera = -1) const;
	Eigen::Vector3f getPreferredTarget(const VisFrameLock &visFrame) const;

	struct
	{ // Override visualised frame
		FrameNum focusedNum = 0;
		bool visFocused = false;
	} frame;

	struct
	{ // Visualisation of general pipeline inputs and intermediate outputs
		bool showMarkerRays = false;
		bool showClustersTri3D = false;
		bool showClusters2DTri = false;
		bool showClusters2D = false;
	} pipeline;

	struct
	{
		CameraID hoveredID = CAMERA_ID_NONE; // Hovered in 3D View
		std::set<CameraID> boundedIDs; // In mouse drag bounds in 3D View
		std::set<CameraID> selectedIDs; // In mouse drag bounds in 3D View
	} cameras;

	struct
	{
		// Selected tracker to edit, selected in trackers UI
		int selectedID = 0;

		// Active tracker to focus on, selected in pipeline UI, affects view3D and insights
		int focusedID = 0;
		bool focusTrackingInsights = false, focusTrackerCompare = false;
	} tracker;

	struct
	{ // Visualisation of trackers
		// Base tracker state visualisation
		bool showOrphanedIMUs = false;
		bool showSearchBounds = false;
		bool showTargetObserved = true, showTargetPredicted = false, showTargetFiltered = true, showTargetFilteredCamera = false;
		bool showPoseExtrapolated = false, showInertialIntegrated = false, showInertialFused = false, showInertialFiltered = false;

		// Tracker covariance visualisation
		bool showCovariancePos = true, showCovarianceRot = false;
		float scaleCovariance = 10.0f;
		bool showCovarianceSamples = false;
		float covSamplesSize = 0.5f;
		float covSamplesScaling = 10.0f;

		// Show past states as trail
		int trailLength = 0;
	} tracking;

	struct
	{ // Target matching debugging

		// Debugging settings
		bool showUncertaintyAxis = false;
		bool debugMatchingState = true;
		int debugFocusStage = 0;
		int debugFocusPoint = -1;
		bool onlyFocusPoint = false;
		bool showAllLabels = false;

		struct
		{ // Debugging state
			int frameNum = -1, trackerID = 0;
			bool needsUpdate = false;
			const TargetCalibration3D *calib;
			TargetMatch2D initialMatch2D;
			TargetMatch2D targetMatch2D;
			TargetMatch2D editedMatch2D;
			TargetTracking2DData internalData;
			bool showInitial = false;
			bool showEdited = false;
			bool showEditTools = false;
			std::vector<Bounds2f> targetBounds;
			std::vector<std::vector<SceneLabel>> priLabels;
			std::vector<std::vector<SceneLabel>> secLabels;
			std::vector<std::vector<SceneButton>> editButtons;
		} debug;
	} targetMatching;

	struct
	{ // Virtual trackers visualisation
		bool showRelations = true;
		bool debugRelationsReverse;
		bool debugUpVectors;
	} virtTrackers;

	struct
	{ // Tracked marker visualisation and debugging

		uint32_t hoveredID = 0; // Hovered in 3D View
		std::set<uint32_t> boundedIDs; // In mouse drag bounds in 3D View
		std::set<uint32_t> selectedIDs; // Selected in 3D View

		// Marker covariance visualisation
		bool showCovarianceIn3DView = false;
		bool showCovarianceInCam2D = false;
		bool showCovarianceInCam3D = false;
		float scaleCovariance = 3.0f;

		// Marker search area visualisation
		bool showAllSearchesIn3DView = false;
		bool showMissingSearchesIn3DView = false;
	} markers;

	struct
	{ // Target inspection, editing and visualisation outside of target calibration

		// Selection of target for inspection
		int inspectingID = 0;
		char inspectingSource = 'N';
		TargetCalibration3D inspectingCalib;
		IMUCalib *inspectingIMU;

		// Inspection visualisation and editing
		std::vector<bool> markerSelect;
		bool focusOnMarkerSelection = false;
		int markerFocused = -1; // Hovered in "Insights/Target Markers" Sequencer
		int markerHovered = -1; // Hovered in 3D View
		bool markerObservations = false;
		bool markerViewCones = true;
		float adjViewAngle = 0.0f;
	} target;

	struct
	{ // Target calibration editing & visualisation overlay
	
		// Currently edited assembly stage
		std::shared_ptr<TargetAssemblyBase> edit = nullptr;
		bool editingMarkers, editingViewCones;
		int highlightedObservation = -1, selectedObservation = -1;
		float adjViewAngle = 0.0f, setViewAngle = 0.0f;

		// Selection of existing target views or assembly stages
		std::shared_ptr<TargetView> view = nullptr;
		std::shared_ptr<TargetAssemblyStage> stage = nullptr;
		int stageSubIndex = -1, stageSubSubIndex = -1;

		// Frame within VisTargetLock
		int frameIdx = 0, frameNum = 0;
	} targetCalib;
	VisTargetLock lockVisTarget() const;
	bool resetVisTarget(bool keepFrame = true);
	void updateVisTarget(const VisTargetLock &visTarget);
	void updateVisTarget();

	struct
	{ // Comparision and visualisation of sequence2D observations
		struct ObservationCompare
		{
			std::vector<BlockedVector<Eigen::Vector2f>> visPoints;
			std::size_t markerCount, obsCount, triCount;
		};
		std::vector<ObservationCompare> savedObs;
		int64_t savedObsSel = -1;
	} observations;

	struct
	{ // Incrementally updated snapshot of sequence2D observations

		// Not synchronised, only updated by UpdateIncrementalObservationVis
		// And read by UI right after
		int frameStable = 0; // Last time the stable list was updated
		std::size_t pointsStable = 0, pointsUnstable = 0;
		std::map<int, int> frameIndices;
		std::vector<int> cameraTriObservations;
		int markerCount = 0; // To check if observations were cleared
		OptFrameNum lastFrameUpdated = -1;
		OptFrameNum resetFirstFrame = -1;

		// Additional debug for target view aquisition
		bool showSeq2DTrail = false;
		bool showSeq2DLabels = false;
	} incObsUpdate = {};

	struct
	{ // Visualisation of room calibration and reference points in virtual space

		// TODO: Add other cameras, floorplane once calibrated, etc. for camera view
		bool showOrigin = false;
		Eigen::Vector3f origin = Eigen::Vector3f::Zero();
	} room;

	struct
	{ // Visualisation settings of image frames
		float brightness = -0.02f;
		float contrast = 3.0f;
	} image;

	struct
	{ // Debug & visualisation of calibrations
		bool showFoVCircle, showFoVBounds, showDesignCalib;
		float circularFoV = 90.0f;
		std::array<float,3> boundsFoV = { 80, 60, 100 };
		std::vector<CameraCalib> designCalibs;
	} calib;

	struct
	{ // Debugging of WIP rotation generation for future target probing
		bool visualise = false;

		float pointSize = 10.0f;

		float shellRadiusIncrease = 1.1f;

		int hideShellPoints = 0;
		int hideRollShells = 0;

		float minNeighbourAngle = 20.0f;

		Eigen::Vector3f sphereOrigin = Eigen::Vector3f(0, 0, 2);
		Eigen::Vector3f boxOrigin = Eigen::Vector3f(2, 0, 1);
		float boxScale = 0.4f;
	} rotationGeneration;
};

struct View3D
{
	// General projection
	float viewFoV = 65.0f;
	float fInv = fInvFromFoV(viewFoV);
	float pitch = 0, heading = 0;
	Eigen::Isometry3f viewTransform;

	// Orbit view
	bool explicitOrbit, orbit;
	float distance;
	Eigen::Vector3f target;

	// Virtual Camera View
	int virtualCameraTrackerID = 0;
	float cameraFoV;
	Eigen::Matrix3f cameraOpticalTransform;

	// Mouse Interaction (though click may be remapped to any key)
	bool rotatingView = false;
	Eigen::Vector2f mousePos;
	bool mouseIn;
	int selectingBounded = 0;
	Eigen::Vector2f selectMouseStart;
	Bounds2f selectBounds;
	struct Clickable { ImGuiKey key; char source; int64_t id; int priority; };
	Clickable clickReg = {};

	bool sidePanelOpen = true;

	inline Eigen::Projective3f getProj(float aspect) const
	{
		Eigen::Projective3f proj;
		const float zNear = 0.0001f/2, zFar = 100; // 0.1mm-100m
		const float a = -(zFar+zNear)/(zFar-zNear), b = (2*zNear*zFar)/(zFar-zNear);
		float sY = 1.0f / fInv;
		float sX = sY*aspect;
		// Projection - negative z because of blender-style camera coordinate system
		proj.matrix() <<
			sX, 0, 0, 0,
			0, sY, 0, 0,
			0, 0, a, b,
			0, 0, 1, 0;
		return proj;
	}

	void setVirtualCamera(const TrackerConfig &tracker);
	void resetVirtualCamera();
};

/**
 * Interface for the AsterTrack application
 */
struct InterfaceState
{
	bool init = false;

	// Window and Platform state
	GLFWwindow *glfwWindow = nullptr;
	bool useCustomHeader = false;
	bool loadedSettingsIni = false;
	bool setCloseInterface = false;

	// Render state
	TimePoint_t renderTime, updateTime;
	float deltaTime;
	int requireUpdates = 3;
	bool requireRender;

	// UI Theme
	bool isDarkMode = true;
	IconSet lightModeIcons, darkModeIcons;
	IconSet &icons() { return isDarkMode? darkModeIcons : lightModeIcons; }
	ImVec2 iconSize() { return ImVec2(ImGui::GetFontSize()*6/5, ImGui::GetFontSize()); }
	ImVec2 iconFrame() { return iconSize() + ImGui::GetStyle().FramePadding*2; }
	ImFont *mainFont;
	struct {
		ImFont *imgui, *icon, *karla, *notoSans;
	} fonts = {};

	// Window state
	ImGuiID dockspaceID;
	std::array<InterfaceWindow, INTERFACE_WINDOWS_MAX> windows;

	// General visualisation state
	VisualisationState visState;

	// Camera Views state
	std::map<CameraID, CameraView> cameraViews;
	int camerasConnecting = 0;
	int gridColumns;
	ImVec2 gridCellSize;
	bool cameraListDirty = false;
	bool cameraGridDirty = false;

	// Further dirty flags
	bool calibrationsDirty = false;
	bool frameRelevantParametersDirty = false;

	// 3D View state
	View3D view3D;

	// Sequences state
	opaque_ptr<TargetViewSequence> seqTarget;
	opaque_ptr<Marker2DSequence> seqMarker;
	opaque_ptr<TrackingControllerEventSequence> seqEvents;
	bool seqEventsActive = false;
	int64_t seqJumpToPos = -1;

	// Pipeline/PointCalib state
	Synchronised<std::string> calibSamples;
	struct {
		int numCalibrated, numUncalibrated, relCertain, relUncertain;
	} calibState = {};
	int editingLensPreset = -1;
	struct {
		TimePoint_t lastCalc;
		bool calculating, dirty, triggered;
	} calibError = {};

	// Pipeline/TargetCalib state
	std::vector<std::shared_ptr<TargetView>> targetViewsSorted;
	bool targetViewsDirty = false;
	int targetDiscardAfterStage = -1;
	bool targetFramesAdvancing = false;

	// Pipeline/Tracking state
	struct LazyTrackerState
	{ // Copy of a trackers state updated from within interface
		std::string label;
		FrameNum lastTrackedFrame;
		TrackingResult trackState;
		TrackerInertialState imuState;
		StatFloatingf imuSampleInterval;
		std::size_t imuSampleLastStat;
		TimePoint_t imuSampleLastTime;
		TrackerInertialCalibRef inertialCalib;		
	};
	std::map<int, LazyTrackerState> trackerStates;
	struct LazyMarkerState
	{ // Copy of a trackers state updated from within interface
		FrameNum lastTrackedFrame;
	};
	std::map<uint32_t, LazyMarkerState> markerStates;

	// Quick Calibration State
	int quickCalibTargetID = 0;
	bool autoOptTarget = true;

	enum ActionType
	{
		ACTION_NONE = 0,
		ACTION_START_QUICK_CALIB_SELECTION,
		ACTION_START_QUICK_CALIB_CLUSTER,
		ACTION_VIRT_CALIB_UP_VECTOR,
		ACTION_TARGET_APPLY_ORIENTATION,
		ACTION_TARGET_FORWARD_ALIGNMENT,
	};
	struct
	{ // Quick Actions on Trackers
		ActionType type = ACTION_NONE;
		int trackerID;
		FrameNum startFrame;
		TimePoint_t startTime;
	} quickActions;

	// Log state
	BlockedQueue<LogEntry, 16384>::View<true> lastLogView;
	BlockedQueue<LogEntry, 16384> logsFilteredBacklog;
	BlockedVector<std::size_t> logsFiltered;
	std::size_t logsFilterPos = 0;
	int64_t logJumpTo = -1, logSelected = -1, logFocused = -1;
	bool logsStickToNew = true;
	bool logKeepBacklog = false;

	struct FirmwareSetup
	{
		std::string file;
		std::string desc = "Firmware File";
		TimePoint_t lastCheck;
		bool valid = false;
	};
	FirmwareSetup cameraFWSetup = {};
	FirmwareSetup controllerFWSetup = {};

	InterfaceState();
	~InterfaceState();

	bool Init();
	void Exit();

	void UpdateSequences(bool reset = false);
		void ResetIncrementalSequenceVis();
		void UpdateIncrementalSequencesVis(const SequenceData &sequences, bool updateStable, bool rawPoints);
	void UpdateCalibrationError(bool reset = false, bool userTrigger = false);
	void UpdateCalibrations();

	void UpdateCameras();
	void ResetCameras();

	void RequestUpdates(int count = 1);
	void RequestRender();
	void UpdateUI();
	void RenderUI(bool fullUpdate = true);
	void ResetWindowLayout();
	static void StyleSizingDefault(ImGuiStyle *dst = nullptr);
	static void StyleSizingAsterDark(ImGuiStyle *dst = nullptr);
	static void StyleColorsAsterDark(ImGuiStyle* dst = nullptr);

	void UpdateMainMenuBar();

	void Update3DViewUI(InterfaceWindow &window);
	void UpdateCameraViews(InterfaceWindow &window);
		void UpdateDetachedCameraView(CameraView &camera);
		void UpdateCameraUI(CameraView &camera);
		void ShowConnectingCameraUI(int index);
		bool UpdateCameraGrid();
	void UpdateVisualisationSettings(InterfaceWindow &window);

	void UpdatePipeline(InterfaceWindow &window);
		void UpdatePipelineCalibSection();
		void UpdatePipelineObservationSection();
		void UpdatePipelinePointCalib();
		void UpdatePipelineTargetCalib();
	void UpdateControl(InterfaceWindow &window);

	void UpdateLogging(InterfaceWindow &window);
		void MaintainFilteredLogs();
	void UpdateInsights(InterfaceWindow &window);

	void UpdateTrackers(InterfaceWindow &window);
		void StartQuickTargetCalib(float expandRadius = 0.0f);
		void UpdateQuickTargetCalib();
		void ManualUpCalibrationControl(ServerState &state, TrackerConfig &tracker, bool showPin = true);
		void ApplyOrientationControl(ServerState &state, TrackerConfig &tracker, bool showPin = true);
		void ForwardAlignmentControl(ServerState &state, TrackerConfig &tracker, bool showPin = true);
		void TrackerInertialCalibrationControl(PipelineState &pipeline, TrackerInertialCalibRef &calibRef);
	void UpdateIntegrations(InterfaceWindow &window);

	void UpdateDevices(InterfaceWindow &window);
	void UpdateCameraSettings(InterfaceWindow &window);
	void UpdateWirelessSetup(InterfaceWindow &window);

	void UpdateSequenceParameters(InterfaceWindow &window);
	void UpdatePointCalibParameters(InterfaceWindow &window);
	void UpdateTargetCalibParameters(InterfaceWindow &window);
		void UpdateSubsamplingParameters(SubsampleTargetParameters &params, const SubsampleTargetParameters &standard);
	void UpdateTrackingParameters(InterfaceWindow &window);
	void UpdatePipelineParameters(InterfaceWindow &window);
	void UpdateSimulationParameters(InterfaceWindow &window);

	void UpdateLensSelectionTool(InterfaceWindow &window);
	void UpdateTestingTool(InterfaceWindow &window);
	void UpdateProductionTool(InterfaceWindow &window);

	void UpdateStyleUI(InterfaceWindow &window);
	void UpdateImGuiDemoUI(InterfaceWindow &window);
	void UpdateImPlotDemoUI(InterfaceWindow &window);

	void GeneralInput();
	void GeneralUpdate();
};


/*
 * Camera View
 */

enum CameraVisMode
{
	VIS_DEFAULT,
	VIS_TILES,
	VIS_ERROR,
	VIS_EMULATION,
	//VIS_CAMERA_FRAME
};

struct BlobEmulationResults;
struct BlobEmulationVis;

struct CameraVisState
{
	CameraVisMode visMode;

	struct {
		bool rotate180 = true; // Needs to be rotated when hanging from ceiling
		Eigen::Vector2f center = Eigen::Vector2f::Zero();
		Eigen::Vector2f prevCenter;
		bool isDragging; // Manually changing target2D
		float zoom = 1.0f;
		float prevZoom;
		float camZoom = 1.0f;
		float maxZoom = 1.0f;
		bool autoZoom; // Select target2D automatically based on phase
		int autoZoomDelay;
	} view = {};

	struct {
		bool show = false;
		bool showBlobs = true;
		bool syncVis = true;
		bool undistort = true;
		bool followFrame = true;
		unsigned int texID;
	} imageVis = {};

	std::shared_ptr<const CameraImage> image;

	struct {
		bool enabled, update;
		// Options for visualistion
		struct {
			bool maskAll, maskEdge, maskCenter;
			bool blobCam = false, blobEmulated = true;
			bool blobRefined, edgeRefined, edgeOriginal;
			bool blobResegmented, maximaHints, peripheralCenters, resegmentationMask;
			bool labels;
			std::vector<bool> showBlobsMaximaStages;
		} options = {};
		
		std::shared_ptr<BlobEmulationVis> vis;
		std::shared_ptr<BlobEmulationResults> result;
		std::shared_ptr<BlobEmulationResults> newResults;
		std::vector<SceneLabel> labels;
	} emulation = {};

	struct {
		bool dirtyCalib = true, dirtyMode = true;
		std::vector<VisPoint> sensorBorder, frameBorder, maskBorder;
		unsigned int undistortionTexID;
		Eigen::Vector2f undistortMapScale;
	} calibration = {};

	struct
	{
		std::map<int, int> frameIndices;
		BlockedVector<Eigen::Vector2f> ptsStable;
		std::vector<Eigen::Vector2f> ptsUnstable;
		std::vector<Eigen::Vector2f> ptsTemp;
		std::vector<Eigen::Vector2f> ptsInactive;
		std::vector<SceneLabel> labels;
	} observations = {};

	struct {
		bool show;
		// A grid of average error values for VIS_ERROR_VIS
		bool hasMap;
		Eigen::Vector2i mapSize = Eigen::Vector2i::Zero();
		unsigned int errorMapVBO, outlierMapVBO, coverageMapVBO;
		// Individual observation points and their errors for PHASE_Calibration_Point
		unsigned int errorPtsVBO, errorPtsCnt;
	} errors = {};
};

struct CameraView
{
	std::shared_ptr<TrackingCameraState> camera;
	CameraVisState vis = {};
	int gridX, gridY; // Predetermined grid
	ImVec2 size;
	bool resized;
	// ImGui State
	std::string ImGuiTitle;
	bool isDetached, isHidden;
	bool isFocusDetach, isFocusImage;
	int detachedIndex = -1;
};

// UI-only device functions implemented in system/state.cpp
CameraConfig& getCameraConfig(const TrackingCameraState &camera);
std::string getStatusText(const TrackingCameraState &camera);
std::vector<std::string> getCameraDefects(const TrackingCameraState &camera, bool &hasDefects);
std::vector<std::string> getAbnormalStatus(const TrackingCameraState &camera, bool &abnormalStreamingState);
Color getStatusColor(const TrackingCameraState &camera);
Color getStatusColor(const TrackingControllerState &controller);

#endif // UI_H