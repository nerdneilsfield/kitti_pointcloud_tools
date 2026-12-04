#pragma once

#include "gui/jobs/job_system.hpp"
#include "gui/jobs/ui_events.hpp"
#include "gui/inspection_settings.hpp"
#include "gui/player/playback_engine.hpp"
#include "gui/player/sequence_frame_cache.hpp"
#include "gui/scene/render_adapter.hpp"
#include "gui/scene/scene.hpp"
#include "gui/viewport/session.hpp"
#include "gui/web/asset_stager.hpp"
#include "kpt/types.hpp"
#include "kpt/workflow/workflow.hpp"

#ifndef KPT_WEB_BUILD
#include "gui/viewport/recording.hpp"
#endif

#include <imgui.h>

#include <array>
#include <chrono>
#include <cstdint>
#include <filesystem>
#include <functional>
#include <memory>
#include <optional>
#include <string>
#include <unordered_map>
#include <vector>

namespace kpt::gui {

class AppTestAccess;
struct InspectionShareDocument;

class App {
public:
  enum class Tool { Viewer, Player, Convert, Batch, Render };

  App(std::unique_ptr<ViewportRenderer> main_renderer,
      std::unique_ptr<ViewportRenderer> trajectory_renderer,
      unsigned max_workers = 0,
      std::shared_ptr<web::AssetStager> asset_stager = {},
      std::filesystem::path inspection_settings_path = {},
      std::filesystem::path default_screenshot_directory = {});
  ~App();
  App(const App &) = delete;
  App &operator=(const App &) = delete;

  Result<void, AppError> draw(FrameContext &frame_context,
                              FramebufferMetrics metrics);
  [[nodiscard]] bool needsContinuousRedraw() const;
  void installSyntheticSmokeSnapshot();
  void setStartupStyle(const ViewportStyle &style);
  void startViewer(const std::filesystem::path &path);
  void startSequence(workflow::SequenceOptions options, int fps = 10,
                     bool autoplay = false);
  void startSequence(std::shared_ptr<workflow::SequenceSource> sequence,
                     int fps = 10, bool autoplay = false);
  [[nodiscard]] const std::optional<std::string> &launchError() const {
    return launch_error_;
  }
  [[nodiscard]] bool launchCompletedEmpty() const {
    return launch_state_ == LaunchState::Empty;
  }
  std::vector<std::string> takeLaunchWarnings();

private:
  friend class AppTestAccess;

  enum class DialogTarget {
    None,
    ViewerInput,
    PlayerInputDir,
    PlayerLabelDir,
    PlayerPoses,
    PlayerPoses2,
    PlayerSnapshotPrefix,
    InspectionLayerInput,
    InspectionExportOutput,
    InspectionScreenshotOutput,
    PlayerRecordingOutput,
    InspectionShareInput,
    InspectionShareOutput,
    ConvertInput,
    ConvertOutput,
    BatchInputDir,
    BatchOutputDir,
    RenderInput,
    RenderOutputPrefix
  };

  enum class LaunchState { None, Pending, Ready, Empty, Failed };
  enum class InspectionExportScope { ActiveLayer, VisibleLayers, AllLayers };
  enum class InspectionUndoDomain { Scene, Bookmarks };
  using PlaybackDirection = PlaybackEngine::Direction;

  void drawDockspace();
  void drawTools();
  void drawInspector();
  Result<void, AppError> drawViewport(FrameContext &frame_context,
                                      FramebufferMetrics metrics);
  Result<void, AppError> drawTrajectory(FrameContext &frame_context,
                                        FramebufferMetrics metrics);
  void drawJobsAndLog();
  void drawFileDialog();
  void drawAboutPopup();
  void drawViewerControls();
  void drawPlayerControls();
  void drawConvertControls();
  void drawBatchControls();
  void drawRenderControls();
  void drawDisplayControls();
  void drawLayerControls();

  void openDialog(DialogTarget target, const char *title, bool directory,
                  bool save, const std::string &current);
  void applyDialogResult(const std::string &value);
  void log(std::string message);
  std::optional<std::filesystem::path> decodeUiPath(std::string_view value,
                                                    std::string_view purpose);
  std::string displayPath(const std::filesystem::path &value);
  void loadViewerFile(const std::string &path);
  void loadViewerFile(const std::filesystem::path &path);
  void loadInspectionLayerFile(const std::filesystem::path &path);
  void loadInspectionShareFile(const std::filesystem::path &path);
  void openSequence();
  void openSequence(workflow::SequenceOptions options);
  void openSequence(std::shared_ptr<workflow::SequenceSource> sequence);
  void queueSequence(
      std::function<std::shared_ptr<workflow::SequenceSource>()> create);
  [[nodiscard]] std::uint64_t beginNewSource();
  void requestFrame(std::size_t index, bool apply, bool fit_camera = false);
  void queueCachedFrame(std::size_t index, PointCloudIRGBConstPtr cloud,
                        bool fit_camera, std::uint64_t request_generation,
                        std::uint64_t sequence_generation);
  void queueFrameLoad(std::size_t index, bool apply, bool fit_camera,
                      std::uint64_t request_generation,
                      std::uint64_t sequence_generation,
                      std::vector<std::filesystem::path> staged_assets);
  void togglePlayback(PlaybackDirection direction);
  void resetPlayback();
  [[nodiscard]] static std::optional<std::size_t>
  nextPlaybackFrame(std::size_t current, std::size_t frame_count,
                    PlaybackDirection direction, bool loop);
  void updatePlayback();
#ifndef KPT_WEB_BUILD
  // Remembers that a sequence frame reached the viewport through the playhead
  // advance (not a manual seek), so it is eligible for recording.
  void markPlaybackFrameApplied(std::size_t index);
  // Marks the end of the current playback pass; the recorder stops before the
  // next pass (loop wrap) or after the natural end.
  void markRecordingPassEnded(std::size_t index);
#endif
  void queueSingleConversion();
  void queueBatchConversion();
  void queueRender(bool sequence);
  void queueSnapshotFrame(std::size_t index);
  void registerInspectionLayer(
      std::string source_key, std::shared_ptr<const PointCloudIRGB> cloud,
      std::shared_ptr<const ViewportCloudSnapshot> snapshot,
      CameraUpdate camera_update = CameraUpdate::Preserve);
  void refreshInspectionViewport(
      CameraUpdate camera_update = CameraUpdate::Preserve);
  [[nodiscard]] SceneRenderOptions inspectionSceneRenderOptions(
      const CameraSnapshot &camera,
      std::optional<std::size_t> transient_vertex_cap = {}) const;
  [[nodiscard]] bool retryInspectionUpload(const AppError &failure);
  void refreshInspectionViewportIfRoiDue();
  void scheduleInspectionRoiPreview(bool final_edit = false);
  void dispatchInspectionRoiPreview(bool full_resolution);
  void invalidateInspectionRoiPreview() noexcept;
  void hydrateInspectionRoiControlsFromScene();
  void hydrateInspectionSnapshotsForScene();
  [[nodiscard]] std::uint64_t
  reserveInspectionSnapshotHydration(LayerId layer_id);
  void reconcileInspectionSnapshotHydrations();
  void cancelInspectionSnapshotHydration(
      LayerId layer_id, std::uint64_t hydration_ticket);
  void completeInspectionSnapshotHydration(
      LayerId layer_id, const std::string &source_key,
      const Scene::LayerCloudHydration &hydration,
      std::shared_ptr<const ViewportCloudSnapshot> snapshot,
      std::uint64_t hydration_ticket);
  void fitInspectionVisible();
  void fitInspectionActive();
  void handleInspectionUndoRedo();
  void handleScreenshotHotkey();
  void refreshAfterInspectionHistoryChange();
  [[nodiscard]] std::optional<LayerPickResult>
  pickInspectionLayerFromScreen(float x, float y, PixelExtent viewport);
  void addMeasurementFromLayerPick(const LayerPickResult &pick);
  void addMeasurementFromLocalPick(const PickResult &pick);
  void restorePendingCameraAfterInitialFit();
  void loadInspectionSettings();
  void persistInspectionSettings();
  void drawBookmarkControls();
  void drawInspectionRoiAndExportControls();
  void handleRoiBoxSelectDrag(const ImVec2 &image_min, const ImVec2 &available);
  void handleRoiFaceDrag(const ImVec2 &image_min, const ImVec2 &available);
  void drawInspectionScreenshotControls();
#ifndef KPT_WEB_BUILD
  // Timestamped output path for the F12 / Ctrl+Shift+S hotkey and the
  // "Export snapshot" button; both publish with overwrite=false. An empty
  // return means the panel path failed to resolve and was already logged.
  [[nodiscard]] std::filesystem::path resolveStampedScreenshotPath();
  void drawPlayerRecordingControls();
  void requestPlayerRecording();
  void startPendingPlayerRecording(const ImVec2 &available,
                                   FramebufferMetrics metrics);
  // Per-draw recording step: capture the sequence frame the previous draw
  // presented once playback advanced to it, honor the seconds budget, and
  // finalize at a pass boundary or a satisfied frame budget.
  void updatePlayerRecording();
#endif
  void drawInspectionShareControls();
  [[nodiscard]] std::optional<RoiBox> inspectionRoiFromControls() const;
  void queueInspectionExport();
  void queueInspectionScreenshot();
  void queueInspectionScreenshot(const std::filesystem::path &output,
                                 bool overwrite);
  void capturePendingInspectionScreenshot();
  void queueInspectionShareSave();
  void applyInspectionShare(InspectionShareDocument document,
                            std::filesystem::path share_path);
  void queueInspectionShareLayerLoad(LayerId layer_id, std::string source_key,
                                     std::filesystem::path source_path,
                                     std::uint64_t source_generation);
  void completeInspectionShareLayerLoad(
      LayerId layer_id, const std::string &source_key,
      const Scene::LayerCloudHydration &hydration,
      std::shared_ptr<const PointCloudIRGB> cloud,
      std::shared_ptr<const ViewportCloudSnapshot> snapshot,
      const std::string &display_path, std::uint64_t source_generation);

  // Destruction is reverse declaration order: jobs join first, then GPU
  // sessions, then the UI event queue captured by workers.  The recording
  // session is declared before jobs_ and emplaced in the constructor body,
  // so the encoder worker is joined before the session tears down while the
  // constructor still sees fully built jobs_ and ui_.
  UiEvents ui_;
  ViewportSession main_viewport_;
  ViewportSession trajectory_viewport_;
#ifndef KPT_WEB_BUILD
  std::optional<RecordingSession> recording_session_;
#endif
  JobSystem jobs_;
  std::shared_ptr<web::AssetStager> asset_stager_;

  Tool tool_ = Tool::Viewer;
  DialogTarget dialog_target_ = DialogTarget::None;
  bool dialog_directory_ = false;
  std::deque<std::string> logs_;
  std::vector<std::string> launch_warnings_;

  std::string viewer_input_;
  std::string player_input_dir_;
  std::string player_glob_ = "*";
  std::string player_label_dir_;
  std::string player_poses_;
  std::string player_poses2_;
  std::string player_snapshot_prefix_;
  std::shared_ptr<workflow::SequenceSource> sequence_;
  SequenceFrameCache frame_cache_;
  double interaction_quality_until_ = 0.0;
  std::uint64_t sequence_generation_ = 0;
  PlaybackEngine playback_;
  LaunchState launch_state_ = LaunchState::None;
  std::optional<std::string> launch_error_;

  std::string convert_input_;
  std::string convert_output_;
  int convert_ascii_ = 0;
  bool convert_overwrite_ = false;

  std::string batch_input_dir_;
  std::string batch_output_dir_;
  std::string batch_glob_ = "*";
  int batch_format_ = 1;
  int batch_ascii_ = 0;
  bool batch_overwrite_ = false;

  std::string render_input_;
  std::string render_output_prefix_;
  int render_width_ = 640;
  int render_height_ = 480;
  float render_fov_ = 120.0F;
  int render_projection_ = 0;
  float render_trim_percent_ = 1.0F;
  int render_color_mode_ = 0;
  bool render_overwrite_ = false;
  bool render_views_[10] = {true, true, true, true, true,
                            true, true, true, true, true};

  ViewportStyle main_style_;
  int color_by_ = 0;
  int color_map_ = static_cast<int>(main_style_.color_map);
  bool equalize_ = true;
  float point_size_ = 3.0F;
  float background_[3] = {0.0F, 0.0F, 0.0F};
  bool show_viewport_controls_ = true;
  bool show_about_ = false;
  bool reset_dock_layout_ = false;
  std::optional<bool> compact_dock_layout_;
  std::optional<PixelExtent> viewport_extent_override_for_tests_;
  PixelExtent main_viewport_extent_{1, 1};
#ifndef KPT_WEB_BUILD
  // Extent of the last frame that actually produced a viewport texture.
  // The recording tick compares it with the take's frozen extent: the frame
  // visible when Record was pressed may still carry the 0.75 interaction
  // scale, and the encoders reject a mid-take extent change.
  PixelExtent last_committed_viewport_extent_{1, 1};
#endif
  // Scene is native GUI's sole authoritative inspection state. The viewport is
  // still a single-cloud renderer; SceneRenderAdapter composes visible layers
  // into its world-space compatibility snapshot.
  Scene inspection_scene_;
  SceneRenderAdapter inspection_render_adapter_;
  std::optional<LayerRenderList> inspection_render_list_;
  std::uint64_t inspection_layer_snapshot_revision_ = 0;
  // A successful native GPU upload leaves this cap in place; a failed upload
  // halves it and rebuilds from immutable CPU snapshots.  It is deliberately
  // independent of the RAM admission estimate because no portable VRAM query
  // exists across OpenGL, Metal, and WebGL.
  std::optional<std::size_t> inspection_gpu_vertex_cap_;
  std::optional<LayerId> inspection_last_added_layer_;
  bool inspection_upload_retry_pending_ = false;
  InspectionSettings inspection_settings_;
  InspectionSettingsFile inspection_settings_file_;
  // Fallback location for timestamped screenshots (F12 / Ctrl+Shift+S and the
  // Export snapshot button); provided by the platform downloads directory.
  std::filesystem::path default_screenshot_directory_;
  bool inspection_settings_enabled_ = false;
  // Scene and persisted bookmark histories have distinct state owners. Track
  // the last UI owner so Ctrl+Z/Ctrl+Shift+Z does not unexpectedly undo a
  // stale bookmark after a layer/ROI/measurement edit.
  InspectionUndoDomain inspection_undo_domain_ = InspectionUndoDomain::Scene;
  // A persisted view can only be restored after a cloud has established its
  // default fit.  Consume it once so later source changes keep user intent.
  std::optional<CameraSnapshot> pending_initial_camera_snapshot_;
  std::string bookmark_name_ = "View";
  bool inspection_roi_enabled_ = false;
  // ImGui needs mutable doubles while a user types, but Scene::roi() is the
  // authoritative, undoable state.  This cache is rehydrated after every
  // history transition rather than becoming a competing ROI source of truth.
  bool inspection_roi_controls_need_hydrate_ = true;
  bool inspection_roi_preview_pending_ = false;
  bool inspection_roi_preview_full_resolution_ = false;
  double inspection_roi_preview_due_seconds_ = 0.0;
  double inspection_roi_preview_last_seconds_ = -1.0;
  std::uint64_t inspection_roi_preview_generation_ = 0;
  std::optional<std::uint64_t> inspection_roi_preview_job_;
  struct InspectionSnapshotHydration {
    std::uint64_t ticket = 0;
    std::uint64_t job_id = 0;
  };
  // Each queued build owns a unique ticket. A late cancellation/completion
  // must never clear a newer build for the same LayerId after COW replacement.
  std::unordered_map<LayerId, InspectionSnapshotHydration>
      inspection_snapshot_hydration_layers_;
  std::uint64_t inspection_snapshot_hydration_ticket_ = 0;
  bool inspection_layer_order_dirty_ = false;
  std::array<double, 3> inspection_roi_min_ = {-1.0, -1.0, -1.0};
  std::array<double, 3> inspection_roi_max_ = {1.0, 1.0, 1.0};
  // While armed, the next left-drag on the main viewport draws a selection
  // rectangle instead of orbiting; the drop computes a world-space ROI from
  // the points inside it.
  bool inspection_roi_select_armed_ = false;
  // SUSTechPOINTS-style: the first rectangle replaces the ROI; later
  // rectangles from other views are intersected with it, carving the box.
  bool inspection_roi_select_dragging_ = false;
  std::optional<ImVec2> inspection_roi_select_start_;
  std::optional<RoiBox> inspection_roi_select_preview_;
  // Face-drag editing: the index (0..5) of the ROI face being dragged, and
  // the world-space grab point on that face captured at drag start.
  int inspection_roi_face_drag_ = -1;
  std::optional<Eigen::Vector3d> inspection_roi_face_grab_;
  std::optional<Eigen::Vector3d> inspection_roi_face_plane_origin_;
  std::string inspection_export_output_;
  bool inspection_export_overwrite_ = false;
  InspectionExportScope inspection_export_scope_ =
      InspectionExportScope::ActiveLayer;
  struct InspectionScreenshotRequest {
    std::filesystem::path output;
    std::string output_display;
    bool overwrite = false;
    // A Metal viewport pass belongs to the runtime-owned command buffer.  It
    // cannot be read until renderAndPresent() has committed that buffer, so a
    // request always waits for one subsequent App viewport draw and is
    // captured at the beginning of the following frame.
    std::uint64_t capture_after_viewport_frame = 0;
  };
  std::string inspection_screenshot_output_;
  bool inspection_screenshot_overwrite_ = false;
  std::optional<InspectionScreenshotRequest> inspection_screenshot_request_;
  std::string player_recording_output_;
  bool player_recording_overwrite_ = false;
#ifndef KPT_WEB_BUILD
  // Panel state for the next take; the config is built when Record is
  // pressed and consumed by the first following drawViewport, which computes
  // the frozen extent at render scale 1.0.
  int player_recording_format_ = 0;
  int player_recording_fps_ = 10;
  // 0 = seconds, 1 = point-cloud sequence frames; both reuse the value below.
  int player_recording_limit_mode_ = 0;
  int player_recording_limit_value_ = 3;
  std::optional<RecordingConfig> player_recording_start_config_;
  // Resolved once at construction. Absent ffmpeg only disables the optional
  // MP4 copy; AVI recording keeps working unchanged.
  std::optional<std::filesystem::path> player_recording_ffmpeg_;
  bool player_recording_convert_mp4_ = false;
  // Sequence-frame bookkeeping for the prepared/active take. The capture in
  // drawViewport reads the frame the previous draw presented, so the recorder
  // starts on a newly displayed playback frame, never on one shown before the
  // preparation.
  std::optional<std::size_t> recording_playback_advance_index_;
  std::optional<std::size_t> recording_playback_displayed_index_;
  std::optional<std::size_t> recording_presented_index_;
  // Whether the presented frame was reached by a playhead advance rather
  // than a manual seek. Captured at the end of the draw that rendered it.
  bool recording_presented_from_playback_ = false;
  // Playback state seen by the previous recorder step, so the false -> true
  // transition that starts a prepared take is visible through the real Play
  // button path (the UI toggles playback after updatePlayback ran).
  bool recording_playback_active_ = false;
  std::optional<std::size_t> recording_last_captured_index_;
  std::optional<std::size_t> recording_pass_end_index_;
  // Snapshot of the queue's merge count, taken when the take finalizes; the
  // completion callback runs after the session already dropped its take.
  std::uint64_t player_recording_merged_frames_ = 0;
#endif
  std::uint64_t inspection_viewport_render_count_ = 0;
  // A share parses off-thread. The counter lets a newer document or any new
  // source invalidate a queued UI completion before it replaces Scene state.
  std::uint64_t inspection_share_import_generation_ = 0;
  std::string inspection_share_output_;
  bool inspection_share_overwrite_ = false;
};

// App-level Dear ImGui settings handler for the file-dialog places (the
// user-editable "Bookmarks" group of the left pane). Registers the handler
// with the current Dear ImGui context; call once after context creation and
// before its ini settings are loaded (GuiRuntimeOptions
// on_imgui_context_created). Desktop builds only.
void registerFileDialogPlaces();

} // namespace kpt::gui