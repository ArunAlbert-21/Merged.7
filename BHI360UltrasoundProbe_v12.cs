using System;
using System.Collections.Generic;
using System.Globalization;
using System.IO;
using System.IO.Ports;
using System.Text;
using System.Threading;
using System.Runtime.InteropServices;
using TMPro;
using UnityEngine;
using UnityEngine.EventSystems;
using UnityEngine.UI;
#if UNITY_EDITOR
using UnityEditor;
#endif

/// <summary>
/// BHI360 Ultrasound Probe Controller v11.4
/// 144 Individual Slider Fields (4 per angle × 36 angles max)
/// + FSR402 6x Parallel Force Sensor (single ADC, PA0, 20kΩ pull-down, 0-20N)
///
/// UART output from STM32 (interleaved on same COM port):
///   IMU  : <QUAT,w,x,y,z,ax,ay,az,gx,gy,gz>  @ 100 Hz
///   Force: {"f":X.XX,"raw":X.XX,"cal":0,"adc":NNNN}  @ 20 Hz
///
/// Commands sent TO STM32:
///   "CALIB\n" → zero force calibration
///   "RESET\n" → clear force calibration
///
/// FIXES v11.4:
///   - ReadThread: replaced ReadLine() with character-by-character ring buffer.
///     Packets are extracted by their natural delimiters: < > for QUAT, { } for JSON.
///     This eliminates ALL fragmentation/concatenation problems that caused
///     ParseLine() to silently drop nearly every IMU packet.
///   - ForceSliderMaxN fixed to 20f (your measured 0.6-2.8V → 0-20N range).
///   - ForceAdcRaw exposed as public field (Inspector-visible diagnostic).
///   - ForceDataReceived exposed as public field.
///   - All FSR state variables promoted to public for Inspector visibility.
///   - Firmware FSR_RFIXED=20000, V_TOUCH_LOW=0.55V, V_SATURATED=2.85V, GAMMA=1.8
///   - ForceState public field tracks FSR state machine (0=IDLE,1=ACTIVE,2=SAT,3=CAL,4=ERR)
///   - Slider colors tuned to 0-20N: green 0-8N, yellow 8-15N, red 15-20N
///
/// FIRMWARE PAIRING:
///   Designed to work with main_v4.c (UltraSimXR PROBE v4.0).
///   v4.0 firmware adds FSR_QUAT_GUARD_MS=10 timing guard in FSR_Update() to
///   prevent FSR JSON from interrupting an in-progress QUAT UART transmission.
///   With this guard, the character-by-character parser here always receives
///   clean, non-interleaved packets and both IMU + Force data work simultaneously.
/// </summary>
public class BHI360UltrasoundProbe : MonoBehaviour, IDisposable
{
    // ========================================================================
    //                  76 SLIDER FIELDS - DRAG AND DROP HERE
    // ========================================================================

    [Header("////////// 0 DEGREE SLIDERS //////////")]
    public Slider yaw0_forward;
    public Slider yaw0_backward;
    public Slider yaw0_left;
    public Slider yaw0_right;

    [Header("////////// 10 DEGREE SLIDERS //////////")]
    public Slider yaw10_forward;
    public Slider yaw10_backward;
    public Slider yaw10_left;
    public Slider yaw10_right;

    [Header("////////// 20 DEGREE SLIDERS //////////")]
    public Slider yaw20_forward;
    public Slider yaw20_backward;
    public Slider yaw20_left;
    public Slider yaw20_right;

    [Header("////////// 30 DEGREE SLIDERS //////////")]
    public Slider yaw30_forward;
    public Slider yaw30_backward;
    public Slider yaw30_left;
    public Slider yaw30_right;

    [Header("////////// 40 DEGREE SLIDERS //////////")]
    public Slider yaw40_forward;
    public Slider yaw40_backward;
    public Slider yaw40_left;
    public Slider yaw40_right;

    [Header("////////// 50 DEGREE SLIDERS //////////")]
    public Slider yaw50_forward;
    public Slider yaw50_backward;
    public Slider yaw50_left;
    public Slider yaw50_right;

    [Header("////////// 60 DEGREE SLIDERS //////////")]
    public Slider yaw60_forward;
    public Slider yaw60_backward;
    public Slider yaw60_left;
    public Slider yaw60_right;

    [Header("////////// 70 DEGREE SLIDERS //////////")]
    public Slider yaw70_forward;
    public Slider yaw70_backward;
    public Slider yaw70_left;
    public Slider yaw70_right;

    [Header("////////// 80 DEGREE SLIDERS //////////")]
    public Slider yaw80_forward;
    public Slider yaw80_backward;
    public Slider yaw80_left;
    public Slider yaw80_right;

    [Header("////////// 90 DEGREE SLIDERS //////////")]
    public Slider yaw90_forward;
    public Slider yaw90_backward;
    public Slider yaw90_left;
    public Slider yaw90_right;

    [Header("////////// 100 DEGREE SLIDERS //////////")]
    public Slider yaw100_forward;
    public Slider yaw100_backward;
    public Slider yaw100_left;
    public Slider yaw100_right;

    [Header("////////// 110 DEGREE SLIDERS //////////")]
    public Slider yaw110_forward;
    public Slider yaw110_backward;
    public Slider yaw110_left;
    public Slider yaw110_right;

    [Header("////////// 120 DEGREE SLIDERS //////////")]
    public Slider yaw120_forward;
    public Slider yaw120_backward;
    public Slider yaw120_left;
    public Slider yaw120_right;

    [Header("////////// 130 DEGREE SLIDERS //////////")]
    public Slider yaw130_forward;
    public Slider yaw130_backward;
    public Slider yaw130_left;
    public Slider yaw130_right;

    [Header("////////// 140 DEGREE SLIDERS //////////")]
    public Slider yaw140_forward;
    public Slider yaw140_backward;
    public Slider yaw140_left;
    public Slider yaw140_right;

    [Header("////////// 150 DEGREE SLIDERS //////////")]
    public Slider yaw150_forward;
    public Slider yaw150_backward;
    public Slider yaw150_left;
    public Slider yaw150_right;

    [Header("////////// 160 DEGREE SLIDERS //////////")]
    public Slider yaw160_forward;
    public Slider yaw160_backward;
    public Slider yaw160_left;
    public Slider yaw160_right;

    [Header("////////// 170 DEGREE SLIDERS //////////")]
    public Slider yaw170_forward;
    public Slider yaw170_backward;
    public Slider yaw170_left;
    public Slider yaw170_right;

    [Header("////////// 180 DEGREE SLIDERS //////////")]
    public Slider yaw180_forward;
    public Slider yaw180_backward;
    public Slider yaw180_left;
    public Slider yaw180_right;

    [Header("////////// 190 DEGREE SLIDERS (360 MODE) //////////")]
    public Slider yaw190_forward;
    public Slider yaw190_backward;
    public Slider yaw190_left;
    public Slider yaw190_right;

    [Header("////////// 200 DEGREE SLIDERS (360 MODE) //////////")]
    public Slider yaw200_forward;
    public Slider yaw200_backward;
    public Slider yaw200_left;
    public Slider yaw200_right;

    [Header("////////// 210 DEGREE SLIDERS (360 MODE) //////////")]
    public Slider yaw210_forward;
    public Slider yaw210_backward;
    public Slider yaw210_left;
    public Slider yaw210_right;

    [Header("////////// 220 DEGREE SLIDERS (360 MODE) //////////")]
    public Slider yaw220_forward;
    public Slider yaw220_backward;
    public Slider yaw220_left;
    public Slider yaw220_right;

    [Header("////////// 230 DEGREE SLIDERS (360 MODE) //////////")]
    public Slider yaw230_forward;
    public Slider yaw230_backward;
    public Slider yaw230_left;
    public Slider yaw230_right;

    [Header("////////// 240 DEGREE SLIDERS (360 MODE) //////////")]
    public Slider yaw240_forward;
    public Slider yaw240_backward;
    public Slider yaw240_left;
    public Slider yaw240_right;

    [Header("////////// 250 DEGREE SLIDERS (360 MODE) //////////")]
    public Slider yaw250_forward;
    public Slider yaw250_backward;
    public Slider yaw250_left;
    public Slider yaw250_right;

    [Header("////////// 260 DEGREE SLIDERS (360 MODE) //////////")]
    public Slider yaw260_forward;
    public Slider yaw260_backward;
    public Slider yaw260_left;
    public Slider yaw260_right;

    [Header("////////// 270 DEGREE SLIDERS (360 MODE) //////////")]
    public Slider yaw270_forward;
    public Slider yaw270_backward;
    public Slider yaw270_left;
    public Slider yaw270_right;

    [Header("////////// 280 DEGREE SLIDERS (360 MODE) //////////")]
    public Slider yaw280_forward;
    public Slider yaw280_backward;
    public Slider yaw280_left;
    public Slider yaw280_right;

    [Header("////////// 290 DEGREE SLIDERS (360 MODE) //////////")]
    public Slider yaw290_forward;
    public Slider yaw290_backward;
    public Slider yaw290_left;
    public Slider yaw290_right;

    [Header("////////// 300 DEGREE SLIDERS (360 MODE) //////////")]
    public Slider yaw300_forward;
    public Slider yaw300_backward;
    public Slider yaw300_left;
    public Slider yaw300_right;

    [Header("////////// 310 DEGREE SLIDERS (360 MODE) //////////")]
    public Slider yaw310_forward;
    public Slider yaw310_backward;
    public Slider yaw310_left;
    public Slider yaw310_right;

    [Header("////////// 320 DEGREE SLIDERS (360 MODE) //////////")]
    public Slider yaw320_forward;
    public Slider yaw320_backward;
    public Slider yaw320_left;
    public Slider yaw320_right;

    [Header("////////// 330 DEGREE SLIDERS (360 MODE) //////////")]
    public Slider yaw330_forward;
    public Slider yaw330_backward;
    public Slider yaw330_left;
    public Slider yaw330_right;

    [Header("////////// 340 DEGREE SLIDERS (360 MODE) //////////")]
    public Slider yaw340_forward;
    public Slider yaw340_backward;
    public Slider yaw340_left;
    public Slider yaw340_right;

    [Header("////////// 350 DEGREE SLIDERS (360 MODE) //////////")]
    public Slider yaw350_forward;
    public Slider yaw350_backward;
    public Slider yaw350_left;
    public Slider yaw350_right;

    // ========================================================================
    //                  SAVE SETTINGS
    // ========================================================================

    [Header("---------- SAVE LOCATION ----------")]
    public string saveLocation = "";
    public Button browseSaveLocationButton;
    public Button openSaveDirectoryButton;
    public Button setupSaveLocationButton;
    [Tooltip("Assign the LoginUIController to let probe mark setup as complete")]
    public LoginUIController loginController;
    public TextMeshProUGUI saveLocationText;

    [Header("---------- FOLDER STRUCTURE ----------")]
    public string rootFolderName = "SimCapture";
    public string fileNamePrefix = "frame";

    [Header("---------- CONTROLS ----------")]
    public KeyCode startCaptureKey = KeyCode.Return;
    public KeyCode cancelKey = KeyCode.Escape;

    [Header("---------- CAPTURE ANGLES ----------")]
    public float forwardStopAngle = 60f;
    public float backwardStopAngle = -60f;
    public float rollLeftStopAngle = 30f;
    public float rollRightStopAngle = -30f;

    [Header("---------- YAW CAPTURE SETTINGS ----------")]
    public int currentCaptureYaw = 0;
    public int currentSliderIndex = 0;

    [Header("---------- START YAW (EXACT MATCH) ----------")]
    [Tooltip("To START capture, yaw must match EXACTLY within this tolerance.")]
    public float startYawTolerance = 1f;

    [Header("---------- CAPTURE TOLERANCE (SHAKY HANDS) ----------")]
    [Tooltip("DURING capture, this more relaxed tolerance is used for shaky hands")]
    public float yawTolerance = 15f;

    [Header("---------- MASTER FILTER ----------")]
    [Tooltip("When enabled: all filters active. When disabled: raw unfiltered values pass through.")]
    public bool enableFilters = true;

    [Header("---------- YAW STABILIZATION ----------")]
    public float yawJumpFilter = 40f;
    public int yawJumpConfirmFrames = 3;
    [Range(10f, 60f)]
    public float yawFreezeAngle = 25f;
    private float _lastStableYaw = 0f;
    private float _neutralYaw = 0f;
    private int _yawJumpCount = 0;
    private bool _yawInitialized = false;

    [Header("---------- PITCH/ROLL STABILIZATION ----------")]
    public float pitchRollJumpFilter = 45f;
    private float _lastStablePitch = 0f;
    private float _lastStableRoll = 0f;
    private int _pitchJumpCount = 0;
    private int _rollJumpCount = 0;

    [Header("---------- TOLERANCE ----------")]
    public float rollTolerance = 20f;
    public float pitchTolerance = 20f;

    [Header("---------- RECORDING STATUS ----------")]
    public bool isRecording = false;
    public bool isAutoProgressing = false;
    public bool isWaitingForYaw = false;
    public int framesCaptured = 0;
    public int forwardFramesCaptured = 0;
    public int backwardFramesCaptured = 0;
    public int rollLeftFramesCaptured = 0;
    public int rollRightFramesCaptured = 0;
    public int lastForwardFrameNumber = 0;
    public int lastRollLeftFrameNumber = 0;
    public string captureStatus = "Press ENTER to start capture";

    [Header("---------- PROGRESS TRACKING ----------")]
    public int totalYawsCaptured = 0;
    public int totalYawsToCapture { get { return _yawAngles.Length; } }
    public string overallProgress = "0 YAW captured";

    [Header("---------- FRAME TRACKING ----------")]
    [TextArea(5, 15)]
    public string frameTrackingDisplay = "";
    [TextArea(2, 5)]
    public string missingFramesDisplay = "";
    public int totalExpectedFrames = 0;
    public int totalCapturedFrames = 0;
    public int totalMissingFrames = 0;

    public string currentSessionPath = "";
    public string forwardPath = "";
    public string backwardPath = "";
    public string rollLeftPath = "";
    public string rollRightPath = "";

    public enum CapturePhase { None, WaitingForYaw, WaitingForEnter, PitchForward, ReturnToZero, PitchBackward, RollLeft, RollRight, Complete }
    public CapturePhase currentPhase = CapturePhase.None;

    private HashSet<int> _capturedDegrees = new HashSet<int>();
    private static readonly int[] _yawAngles180 = { 0, 10, 20, 30, 40, 50, 60, 70, 80, 90, 100, 110, 120, 130, 140, 150, 160, 170, 180 };
    private static readonly int[] _yawAngles360 = { 0, 10, 20, 30, 40, 50, 60, 70, 80, 90, 100, 110, 120, 130, 140, 150, 160, 170, 180, 190, 200, 210, 220, 230, 240, 250, 260, 270, 280, 290, 300, 310, 320, 330, 340, 350 };
    private int[] _yawAngles { get { return enable360Capture ? _yawAngles360 : _yawAngles180; } }

    [Header("---------- SERIAL CONNECTION ----------")]
    public string portName = "COM9";
    public int baudRate = 115200;
    public bool autoConnect = true;
    public bool autoReconnect = true;
    public bool autoFindPort = true;
    [Range(0.5f, 3f)]
    public float autoScanTimeout = 1.5f;
    public int readTimeout = 100;

    [Header("---------- 3D OBJECT ----------")]
    public Transform targetObject;
    [Range(0f, 0.5f)]
    public float objectSmoothing = 0.1f;

    [Header("---------- FINAL ANGLES ----------")]
    public float Yaw = 0f;
    public float Pitch = 0f;
    public float Roll = 0f;

    [Header("---------- RAW ANGLES ----------")]
    public float RawYaw = 0f;
    public float RawPitch = 0f;
    public float RawRoll = 0f;

    [Header("---------- OFFSETS ----------")]
    public float YawOffset = 0f;
    public float PitchOffset = 0f;
    public float RollOffset = 0f;

    [Header("---------- DISPLAY OFFSET (Protractor Alignment) ----------")]
    [Range(0f, 359f)]
    public float YawDisplayOffset = 0f;

    [Header("---------- ENTER-PER-YAW MODE ----------")]
    public bool requireEnterPerYaw = true;

    [Header("---------- STRICT INCREMENTAL CAPTURE ----------")]
    public bool strictIncremental = false;

    [Header("---------- CLAMP PITCH/ROLL ----------")]
    public bool clampPitchRoll = false;

    [Header("---------- YAW LOCK DURING CAPTURE ----------")]
    public bool enableYawLock = false;

    [Header("---------- 360 CAPTURE ----------")]
    public bool enable360Capture = false;
    public Toggle enable360CaptureToggle;

    [Header("---------- CONTINUOUS CAPTURE ----------")]
    public bool continuousCapture = false;

    [Header("---------- CALIBRATION ORIGIN ----------")]
    public bool useProtractorZero = true;
    [Range(0f, 359f)]
    public float calibrationOrigin = 0f;

    [Header("---------- VISUAL NORTH (3D Object & Joystick) ----------")]
    [Range(0f, 359f)]
    public float visualNorthOffset = 270f;

    [Header("---------- STABILIZATION ----------")]
    [Range(1, 10)]
    public int stabilizationFrames = 3;

    [Header("---------- AXIS INVERSION ----------")]
    public bool InvertYaw = false;
    public bool InvertPitch = false;
    public bool InvertRoll = false;

    [Header("---------- QUATERNION DATA ----------")]
    public float QuatW = 1f;
    public float QuatX = 0f;
    public float QuatY = 0f;
    public float QuatZ = 0f;

    [Header("---------- SENSOR DATA ----------")]
    public float GyroX = 0f, GyroY = 0f, GyroZ = 0f;
    public float AccelX = 0f, AccelY = 0f, AccelZ = 0f;

    [Header("---------- CONNECTION STATUS ----------")]
    public bool IsConnected = false;
    public bool IsCalibrated = false;
    public bool IsReceivingData = false;
    public float PacketsPerSecond = 0f;
    public int TotalPackets = 0;
    public string FirmwareStatus = "Not Connected";
    public bool FirmwareReady = false;

    [Header("---------- CAPTURE CARD ----------")]
    public RawImage captureDisplay;
    public string captureDeviceName = "USB Video";
    public int captureWidth = 1280;
    public int captureHeight = 720;
    public int captureFPS = 30;

    // ========================================================================
    //         FSR402 FORCE SENSOR — ALL PUBLIC FOR INSPECTOR VISIBILITY
    // ========================================================================

    // ========================================================================
    //         FSR STATE ENUM (mirrors firmware FSR_State_t)
    // ========================================================================

    public enum ForceStateCode
    {
        Idle        = 0,   // No contact — voltage below touch threshold
        Active      = 1,   // Contact, computing 0-20N
        Saturated   = 2,   // Voltage above saturation, clamped at 20N
        Calibrating = 3,   // Collecting zero-offset samples
        Error       = 4,   // ADC conversion failed, last good value held
    }

    [Header("========== FSR402 FORCE SENSOR (6x parallel, 20kΩ pull-down, 0-20N) ==========")]

    [Tooltip("Calibrated live force reading in Newtons (after CALIB command)")]
    public float ForceNewtons = 0f;

    [Tooltip("Raw (uncalibrated) force reading in Newtons - most recent single sample")]
    public float ForceRaw = 0f;

    [Tooltip("Raw 12-bit ADC count (0-4095) from PA0. At rest with nothing pressed should be near 0. If stuck at 4095 check wiring polarity.")]
    public uint ForceAdcRaw = 0;

    [Tooltip("FSR state machine code from firmware: Idle/Active/Saturated/Calibrating/Error")]
    public ForceStateCode ForceState = ForceStateCode.Idle;

    [Tooltip("True when STM32 has completed force calibration (CALIB command sent)")]
    public bool PressureCalibrated = false;

    [Tooltip("True once the first force packet has been received from STM32")]
    public bool ForceDataReceived = false;

    [Tooltip("Rolling peak force seen since last calibration/reset")]
    public float ForcePeak = 0f;

    [Tooltip("Max force for overallYawProgressSlider full scale. Fixed at 20N matching your 0.6-2.8V measurement.")]
    public float ForceSliderMaxN = 20f;

    [Header("---------- FORCE CALIBRATION BUTTONS ----------")]
    [Tooltip("Button that sends CALIB command to STM32 (zero the force offset)")]
    public Button calibratePressureButton;

    [Tooltip("Button that sends RESET command to STM32 (clear force calibration)")]
    public Button resetPressureButton;

    [Header("---------- FORCE UI ----------")]
    [Tooltip("Optional separate TextMeshPro showing live force value.")]
    public TextMeshProUGUI forceText;

    [Tooltip("Label printed ON the force slider showing live Newtons. Auto-created if left null.")]
    public TextMeshProUGUI forceSliderLabel;

    // ========================================================================
    //                  UI ELEMENTS
    // ========================================================================

    [Header("---------- UI ELEMENTS ----------")]
    public TextMeshProUGUI yawText;
    public TextMeshProUGUI pitchText;
    public TextMeshProUGUI rollText;
    public TextMeshProUGUI connectionStatusText;
    public TextMeshProUGUI firmwareStatusText;
    public TextMeshProUGUI recordingStatusText;
    public TextMeshProUGUI frameTrackingText;
    public TextMeshProUGUI missingFramesText;
    public TextMeshProUGUI selectedYawText;
    public TextMeshProUGUI folderStatusText;
    public TextMeshProUGUI overallProgressText;
    public TextMeshProUGUI waitingForYawText;
    public Button calibrateButton;
    public Button calibrateButton2;
    public Button calibrateYawButton;
    public Button connectButton;
    public Button resetButton;
    public Button recordButton;
    public Button clearButton;
    public Button clearAllButton;
    public Button cancelButton;
    public Button yawBackButton;
    public Button yawFrontButton;
    public TMP_Dropdown yawDropdown;
    public Toggle clampPitchRollToggle;
    public Toggle yawLockToggle;
    public Toggle masterFilterToggle;
    public Toggle continuousCaptureToggle;

    [Header("---------- DIRECTION CONTROLS ----------")]
    public TMP_Dropdown directionDropdown;
    public Button directionBackButton;
    public Button directionFrontButton;
    public Button clearDirectionButton;

    [Header("---------- CAPTURE PROGRESS ----------")]
    [Tooltip("Per-direction slider: fills for each direction during capture.")]
    public Slider directionProgressSlider;

    [Tooltip("FORCE SLIDER: Shows live FSR402 force (0 to 80 N). Assign in Inspector.")]
    public Slider overallYawProgressSlider;

    [Tooltip("Shows current direction and frame count during capture.")]
    public TextMeshProUGUI captureProgressText;

    [Header("---------- RECORDING INDICATOR ----------")]
    public Image recordingIndicatorImage;
    [Range(0.2f, 5f)]
    public float recordingPulseTime = 1f;

    [Header("---------- CAPTURE PULSE IMAGES ----------")]
    public Image capturePulseImageA;
    public Image capturePulseImageB;
    [Range(0.1f, 5f)]
    public float capturePulseSpeed = 1.5f;
    [Range(0f, 1f)]
    public float capturePulseMinAlpha = 0.33f;

    [Header("---------- RETURN TO ZERO ----------")]
    public bool waitForReturnToZero = true;
    public Image returnToZeroImage;
    [Range(0.5f, 5f)]
    public float returnToZeroTolerance = 2f;
    [Range(0.5f, 3f)]
    public float returnToZeroStableTime = 1f;

    [Header("---------- JOYSTICK ----------")]
    public RectTransform joystickDot;
    public RectTransform joystickDirectionIndicator;
    public float joystickRadius = 100f;
    public float joystickMaxAngle = 60f;

    // ========================================================================
    //                  EVENTS
    // ========================================================================

    public event Action<float, float, float> OnAnglesUpdated;
    public event Action OnCalibrated;
    public event Action OnConnected;
    public event Action OnDisconnected;
    public event Action OnRecordingStarted;
    public event Action<int> OnRecordingStopped;
    public event Action<byte[], int, string> OnFrameCaptured;
    public event Action<string> OnPhaseChanged;
    public event Action OnFootageCleared;
    public event Action<float> OnForceUpdated;

    // ========================================================================
    //                  PRIVATE — SERIAL + THREADING
    // ========================================================================

    private SerialPort _serialPort;
    private Thread _readThread;
    private volatile bool _isRunning = false;
    private volatile bool _disposed = false;
    private readonly object _dataLock = new object();

    // IMU staging
    private volatile bool _newData = false;
    private float _tQw, _tQx, _tQy, _tQz;
    private float _tGx, _tGy, _tGz;
    private float _tAx, _tAy, _tAz;

    // Force sensor staging
    private volatile bool _newForceData = false;
    private float _tForce = 0f;
    private float _tForceRaw = 0f;
    private bool _tPressureCalibrated = false;
    private uint _tForceAdcRaw = 0;
    private int _tForceState = 0;

    private Quaternion _sensorQuat = Quaternion.identity;
    private Quaternion _unityQuat = Quaternion.identity;
    private Quaternion _calibrationQuat = Quaternion.identity;
    private Quaternion _calibratedQuat = Quaternion.identity;
    private Quaternion _displayQuat = Quaternion.identity;
    private Quaternion _displayYawOffset = Quaternion.identity;

    private float _sliderRefreshTimer = 0f;
    private const float SLIDER_REFRESH_INTERVAL = 2f;
    private bool _lastProtractorZero = true;
    private int _currentDirectionIndex = 0;
    private static readonly string[] _directionNames = { "Forward", "Backward", "Left", "Right" };
    private static readonly string[] _directionFolders = { "forward", "backward", "left", "right" };

    private float _returnToZeroStableTimer = 0f;
    private bool _returnToZeroReached = false;
    private CapturePhase _nextPhaseAfterReturn = CapturePhase.None;

    private float _capturePulseTimer = 0f;
    private string _nextDirectionLabel = "";
    private bool _returnCheckPitch = true;

    private float[] _yawBuffer = new float[10];
    private float[] _pitchBuffer = new float[10];
    private float[] _rollBuffer = new float[10];
    private int _bufferIndex = 0;
    private int _bufferFilled = 0;

    private float _pitchDrift = 0f;
    private float _rollDrift = 0f;

    private float _ppsTimer = 0f;
    private int _lastPacketCount = 0;
    private float _lastPacketTime = 0f;
    private float _reconnectTimer = 0f;

    private WebCamTexture _camTex;
    private Texture2D _captureTex;
    private bool _isWaitingForEnter = false;
    private int _nextExpectedDeg = 0;

    // ========================================================================
    //                  DISPLAY OFFSET HELPERS
    // ========================================================================

    private float DisplayYaw
    {
        get
        {
            float d = Yaw + YawDisplayOffset;
            d %= 360f;
            if (d < 0f) d += 360f;
            return d;
        }
    }

    private string DisplayCaptureYaw
    {
        get
        {
            float d = (currentCaptureYaw + YawDisplayOffset) % 360f;
            if (d < 0f) d += 360f;
            return d.ToString("F0");
        }
    }

    // ========================================================================
    //                  GET SLIDERS BY YAW ANGLE
    // ========================================================================

    private Slider GetForwardSlider(int yaw)
    {
        switch (yaw)
        {
            case 0: return yaw0_forward; case 10: return yaw10_forward; case 20: return yaw20_forward;
            case 30: return yaw30_forward; case 40: return yaw40_forward; case 50: return yaw50_forward;
            case 60: return yaw60_forward; case 70: return yaw70_forward; case 80: return yaw80_forward;
            case 90: return yaw90_forward; case 100: return yaw100_forward; case 110: return yaw110_forward;
            case 120: return yaw120_forward; case 130: return yaw130_forward; case 140: return yaw140_forward;
            case 150: return yaw150_forward; case 160: return yaw160_forward; case 170: return yaw170_forward;
            case 180: return yaw180_forward; case 190: return yaw190_forward; case 200: return yaw200_forward;
            case 210: return yaw210_forward; case 220: return yaw220_forward; case 230: return yaw230_forward;
            case 240: return yaw240_forward; case 250: return yaw250_forward; case 260: return yaw260_forward;
            case 270: return yaw270_forward; case 280: return yaw280_forward; case 290: return yaw290_forward;
            case 300: return yaw300_forward; case 310: return yaw310_forward; case 320: return yaw320_forward;
            case 330: return yaw330_forward; case 340: return yaw340_forward; case 350: return yaw350_forward;
            default: return null;
        }
    }

    private Slider GetBackwardSlider(int yaw)
    {
        switch (yaw)
        {
            case 0: return yaw0_backward; case 10: return yaw10_backward; case 20: return yaw20_backward;
            case 30: return yaw30_backward; case 40: return yaw40_backward; case 50: return yaw50_backward;
            case 60: return yaw60_backward; case 70: return yaw70_backward; case 80: return yaw80_backward;
            case 90: return yaw90_backward; case 100: return yaw100_backward; case 110: return yaw110_backward;
            case 120: return yaw120_backward; case 130: return yaw130_backward; case 140: return yaw140_backward;
            case 150: return yaw150_backward; case 160: return yaw160_backward; case 170: return yaw170_backward;
            case 180: return yaw180_backward; case 190: return yaw190_backward; case 200: return yaw200_backward;
            case 210: return yaw210_backward; case 220: return yaw220_backward; case 230: return yaw230_backward;
            case 240: return yaw240_backward; case 250: return yaw250_backward; case 260: return yaw260_backward;
            case 270: return yaw270_backward; case 280: return yaw280_backward; case 290: return yaw290_backward;
            case 300: return yaw300_backward; case 310: return yaw310_backward; case 320: return yaw320_backward;
            case 330: return yaw330_backward; case 340: return yaw340_backward; case 350: return yaw350_backward;
            default: return null;
        }
    }

    private Slider GetLeftSlider(int yaw)
    {
        switch (yaw)
        {
            case 0: return yaw0_left; case 10: return yaw10_left; case 20: return yaw20_left;
            case 30: return yaw30_left; case 40: return yaw40_left; case 50: return yaw50_left;
            case 60: return yaw60_left; case 70: return yaw70_left; case 80: return yaw80_left;
            case 90: return yaw90_left; case 100: return yaw100_left; case 110: return yaw110_left;
            case 120: return yaw120_left; case 130: return yaw130_left; case 140: return yaw140_left;
            case 150: return yaw150_left; case 160: return yaw160_left; case 170: return yaw170_left;
            case 180: return yaw180_left; case 190: return yaw190_left; case 200: return yaw200_left;
            case 210: return yaw210_left; case 220: return yaw220_left; case 230: return yaw230_left;
            case 240: return yaw240_left; case 250: return yaw250_left; case 260: return yaw260_left;
            case 270: return yaw270_left; case 280: return yaw280_left; case 290: return yaw290_left;
            case 300: return yaw300_left; case 310: return yaw310_left; case 320: return yaw320_left;
            case 330: return yaw330_left; case 340: return yaw340_left; case 350: return yaw350_left;
            default: return null;
        }
    }

    private Slider GetRightSlider(int yaw)
    {
        switch (yaw)
        {
            case 0: return yaw0_right; case 10: return yaw10_right; case 20: return yaw20_right;
            case 30: return yaw30_right; case 40: return yaw40_right; case 50: return yaw50_right;
            case 60: return yaw60_right; case 70: return yaw70_right; case 80: return yaw80_right;
            case 90: return yaw90_right; case 100: return yaw100_right; case 110: return yaw110_right;
            case 120: return yaw120_right; case 130: return yaw130_right; case 140: return yaw140_right;
            case 150: return yaw150_right; case 160: return yaw160_right; case 170: return yaw170_right;
            case 180: return yaw180_right; case 190: return yaw190_right; case 200: return yaw200_right;
            case 210: return yaw210_right; case 220: return yaw220_right; case 230: return yaw230_right;
            case 240: return yaw240_right; case 250: return yaw250_right; case 260: return yaw260_right;
            case 270: return yaw270_right; case 280: return yaw280_right; case 290: return yaw290_right;
            case 300: return yaw300_right; case 310: return yaw310_right; case 320: return yaw320_right;
            case 330: return yaw330_right; case 340: return yaw340_right; case 350: return yaw350_right;
            default: return null;
        }
    }

    // ========================================================================
    //                  UNITY LIFECYCLE
    // ========================================================================

    private const string SAVE_LOCATION_KEY = "BHI360_SaveLocation";

    private void Start()
    {
        LoadSaveLocation();
        SetupUI();
        SetupYawDropdown();
        SetupDirectionDropdown();
        InitializeAllSliders();
        InitializePressureSlider();
        if (autoConnect) Connect();
        InitializeCaptureCard();
        CheckFolderExists();
        UpdateOverallProgress();
        LoadSliderCountsFromDisk();
        RefreshAllSlidersFromDisk();

        _lastProtractorZero = useProtractorZero;
        visualNorthOffset = useProtractorZero ? 270f : 0f;
    }

    private void LoadSaveLocation()
    {
        if (PlayerPrefs.HasKey(SAVE_LOCATION_KEY))
        {
            string savedPath = PlayerPrefs.GetString(SAVE_LOCATION_KEY);
            if (!string.IsNullOrEmpty(savedPath))
                saveLocation = savedPath;
        }
    }

    private void SaveSaveLocation()
    {
        PlayerPrefs.SetString(SAVE_LOCATION_KEY, saveLocation);
        PlayerPrefs.Save();
    }

    public void SetSaveLocation(string path)
    {
        saveLocation = path;
        SaveSaveLocation();
    }

    private void OnDestroy() => Dispose();
    private void OnApplicationQuit() => Dispose();

    private void Update()
    {
        if (_disposed) return;

        UpdateStatistics();
        CheckConnection();
        ProcessData();
        ProcessForceData();
        UpdateUI();
        UpdateJoystickWithYawRotation();

        if (clampPitchRollToggle != null && clampPitchRollToggle.isOn != clampPitchRoll) clampPitchRollToggle.isOn = clampPitchRoll;
        if (yawLockToggle != null && yawLockToggle.isOn != enableYawLock) yawLockToggle.isOn = enableYawLock;
        if (masterFilterToggle != null && masterFilterToggle.isOn != enableFilters) masterFilterToggle.isOn = enableFilters;
        if (continuousCaptureToggle != null && continuousCaptureToggle.isOn != continuousCapture) continuousCaptureToggle.isOn = continuousCapture;
        if (enable360CaptureToggle != null && enable360CaptureToggle.isOn != enable360Capture) enable360CaptureToggle.isOn = enable360Capture;
        if (enable360CaptureToggle != null)
            enable360CaptureToggle.interactable = !isRecording && !isWaitingForYaw && !_isWaitingForEnter;

        if (_lastProtractorZero != useProtractorZero)
        {
            _lastProtractorZero = useProtractorZero;
            visualNorthOffset = useProtractorZero ? 270f : 0f;
        }

        if (isRecording)
            UpdateCurrentSliders();

        UpdateCaptureProgress();
        UpdateRecordingIndicator();
        UpdateCapturePulseImages();
        UpdatePressureSlider();

        if (!isRecording)
        {
            _sliderRefreshTimer += Time.deltaTime;
            if (_sliderRefreshTimer >= SLIDER_REFRESH_INTERVAL)
            {
                _sliderRefreshTimer = 0f;
                RefreshAllSlidersFromDisk();
                CheckFolderExists();
                UpdateOverallProgress();
            }
        }

        if (Input.GetKeyDown(startCaptureKey) && !isRecording && !isWaitingForYaw && !_isWaitingForEnter)
            StartCapture();

        if (Input.GetKeyDown(cancelKey) && (isRecording || isWaitingForYaw || _isWaitingForEnter))
            CancelCapture();

        if (recordButton != null)
            recordButton.interactable = !isRecording && !isWaitingForYaw && !_isWaitingForEnter;

        bool capturing = isRecording || isWaitingForYaw || _isWaitingForEnter;
        if (capturing)
        {
            if (EventSystem.current != null && EventSystem.current.currentSelectedGameObject != null)
                EventSystem.current.SetSelectedGameObject(null);
        }

        if (isWaitingForYaw && returnToZeroImage != null)
        {
            if (IsYawExactMatch())
                returnToZeroImage.color = new Color(0x36 / 255f, 0xE0 / 255f, 0x00 / 255f, 1f);
            else
                returnToZeroImage.color = new Color(0xE0 / 255f, 0x00 / 255f, 0x00 / 255f, 1f);
        }

        if (isWaitingForYaw && IsYawExactMatch())
        {
            if (requireEnterPerYaw)
            {
                isWaitingForYaw = false;
                _isWaitingForEnter = true;
                currentPhase = CapturePhase.WaitingForEnter;
                captureStatus = DisplayCaptureYaw + "\u00B0 MATCHED PRESS ENTER";
            }
            else
            {
                isWaitingForYaw = false;
                StartCaptureForCurrentYaw();
            }
        }

        if (_isWaitingForEnter)
        {
            if (!IsYawExactMatch())
            {
                _isWaitingForEnter = false;
                isWaitingForYaw = true;
                currentPhase = CapturePhase.WaitingForYaw;
                captureStatus = "YAW DRIFTED ROTATE TO " + DisplayCaptureYaw + "\u00B0";
            }
            else if (Input.GetKeyDown(startCaptureKey))
            {
                _isWaitingForEnter = false;
                StartCaptureForCurrentYaw();
            }
        }

        if (isRecording)
            UpdateCapture();
    }

    // ========================================================================
    //                  FORCE SENSOR METHODS
    // ========================================================================

    private void InitializePressureSlider()
    {
        if (overallYawProgressSlider == null) return;

        ForceSliderMaxN = 20f; // fixed to 0-20N measured range
        overallYawProgressSlider.minValue = 0f;
        overallYawProgressSlider.maxValue = ForceSliderMaxN;
        overallYawProgressSlider.value = 0f;
        overallYawProgressSlider.interactable = false;

        if (forceSliderLabel == null)
        {
            GameObject go = new GameObject("ForceLabel");
            go.transform.SetParent(overallYawProgressSlider.transform, false);
            forceSliderLabel = go.AddComponent<TextMeshProUGUI>();
            forceSliderLabel.fontSize = 16;
            forceSliderLabel.fontStyle = FontStyles.Bold;
            forceSliderLabel.color = Color.white;
            forceSliderLabel.alignment = TextAlignmentOptions.Center;
            RectTransform rt = go.GetComponent<RectTransform>();
            rt.anchorMin = Vector2.zero;
            rt.anchorMax = Vector2.one;
            rt.offsetMin = Vector2.zero;
            rt.offsetMax = Vector2.zero;
        }

        SetSliderFillColor(new Color(0.2f, 0.85f, 0.2f));
        UpdateForceLabel(false, 0f);
    }

    private void SetSliderFillColor(Color c)
    {
        if (overallYawProgressSlider == null) return;
        Transform fillArea = overallYawProgressSlider.transform.Find("Fill Area");
        if (fillArea == null) return;
        Transform fill = fillArea.Find("Fill");
        if (fill == null) return;
        Image img = fill.GetComponent<Image>();
        if (img != null) img.color = c;
    }

    private void UpdateForceLabel(bool received, float newtons)
    {
        if (forceSliderLabel != null)
        {
            forceSliderLabel.text = received
                ? string.Format("{0:F1} N{1}", newtons, PressureCalibrated ? "" : " ●")
                : "-- N";
        }

        if (overallYawProgressSlider != null && received)
        {
            float pct = Mathf.Clamp01(newtons / 20f);
            Color c;
            if (pct < 0.40f)      c = new Color(0.2f, 0.85f, 0.2f);  // green  0-8N
            else if (pct < 0.75f) c = new Color(1.0f, 0.75f, 0.0f);  // yellow 8-15N
            else                   c = new Color(0.9f, 0.15f, 0.15f); // red    15-20N
            SetSliderFillColor(c);
        }
    }

    private void ProcessForceData()
    {
        if (!_newForceData) return;

        float f, r;
        bool cal;
        uint adcRaw;
        int st;
        lock (_dataLock)
        {
            f      = _tForce;
            r      = _tForceRaw;
            cal    = _tPressureCalibrated;
            adcRaw = _tForceAdcRaw;
            st     = _tForceState;
            _newForceData = false;
        }

        ForceNewtons      = f;
        ForceRaw          = r;
        PressureCalibrated = cal;
        ForceAdcRaw       = adcRaw;
        ForceState        = (ForceStateCode)st;
        ForceDataReceived = true;

        if (f > ForcePeak) ForcePeak = f;

        OnForceUpdated?.Invoke(f);
    }

    private void UpdatePressureSlider()
    {
        if (overallYawProgressSlider == null) return;
        overallYawProgressSlider.maxValue = 20f;
        overallYawProgressSlider.value = Mathf.Clamp(ForceNewtons, 0f, 20f);
        UpdateForceLabel(ForceDataReceived, ForceNewtons);
    }

    public void SendForceCalibrate()
    {
        SendCommand("CALIB");
        ForcePeak = 0f;
    }

    public void SendForceReset()
    {
        SendCommand("RESET");
        ForceNewtons = 0f;
        ForceRaw = 0f;
        ForceAdcRaw = 0;
        PressureCalibrated = false;
        ForcePeak = 0f;
        ForceState = ForceStateCode.Idle;
    }

    private void SendCommand(string cmd)
    {
        if (_serialPort == null || !_serialPort.IsOpen) return;
        try
        {
            byte[] bytes = Encoding.ASCII.GetBytes(cmd + "\n");
            _serialPort.Write(bytes, 0, bytes.Length);
        }
        catch (Exception e)
        {
            Debug.LogWarning("SendCommand failed: " + e.Message);
        }
    }

    // ========================================================================
    //                  SLIDER METHODS
    // ========================================================================

    private void InitializeAllSliders()
    {
        int forwardTotal  = (int)forwardStopAngle + 1;
        int backwardTotal = Mathf.Abs((int)backwardStopAngle) + 1;
        int rollLeftTotal = (int)rollLeftStopAngle + 1;
        int rollRightTotal = Mathf.Abs((int)rollRightStopAngle) + 1;

        foreach (int yaw in _yawAngles)
        {
            Slider fwd = GetForwardSlider(yaw); Slider bwd = GetBackwardSlider(yaw);
            Slider left = GetLeftSlider(yaw);   Slider right = GetRightSlider(yaw);

            if (fwd != null)   { fwd.minValue  = 0; fwd.maxValue  = forwardTotal;   fwd.value  = 0; fwd.interactable  = false; }
            if (bwd != null)   { bwd.minValue  = 0; bwd.maxValue  = backwardTotal;  bwd.value  = 0; bwd.interactable  = false; }
            if (left != null)  { left.minValue = 0; left.maxValue = rollLeftTotal;  left.value = 0; left.interactable = false; }
            if (right != null) { right.minValue= 0; right.maxValue= rollRightTotal; right.value= 0; right.interactable= false; }
        }
    }

    private void UpdateCurrentSliders()
    {
        Slider fwd = GetForwardSlider(currentCaptureYaw); Slider bwd = GetBackwardSlider(currentCaptureYaw);
        Slider left = GetLeftSlider(currentCaptureYaw);   Slider right = GetRightSlider(currentCaptureYaw);

        switch (currentPhase)
        {
            case CapturePhase.PitchForward:
                if (fwd != null) fwd.value = forwardFramesCaptured; break;
            case CapturePhase.ReturnToZero: case CapturePhase.PitchBackward:
                if (fwd != null) fwd.value = forwardFramesCaptured;
                if (bwd != null) bwd.value = backwardFramesCaptured; break;
            case CapturePhase.RollLeft:
                if (fwd != null) fwd.value = forwardFramesCaptured;
                if (bwd != null) bwd.value = backwardFramesCaptured;
                if (left != null) left.value = rollLeftFramesCaptured; break;
            case CapturePhase.RollRight: case CapturePhase.Complete:
                if (fwd != null) fwd.value = forwardFramesCaptured;
                if (bwd != null) bwd.value = backwardFramesCaptured;
                if (left != null) left.value = rollLeftFramesCaptured;
                if (right != null) right.value = rollRightFramesCaptured; break;
            default:
                if (fwd != null) fwd.value = forwardFramesCaptured;
                if (bwd != null) bwd.value = backwardFramesCaptured;
                if (left != null) left.value = rollLeftFramesCaptured;
                if (right != null) right.value = rollRightFramesCaptured; break;
        }
    }

    private void ResetCurrentSliders()
    {
        forwardFramesCaptured = 0; backwardFramesCaptured = 0;
        rollLeftFramesCaptured = 0; rollRightFramesCaptured = 0;
        Slider fwd = GetForwardSlider(currentCaptureYaw); Slider bwd = GetBackwardSlider(currentCaptureYaw);
        Slider left = GetLeftSlider(currentCaptureYaw);   Slider right = GetRightSlider(currentCaptureYaw);
        if (fwd != null) fwd.value = 0; if (bwd != null) bwd.value = 0;
        if (left != null) left.value = 0; if (right != null) right.value = 0;
    }

    // ========================================================================
    //                  COMPASS DIRECTION LABELS
    // ========================================================================

    private string _labelForward = "LEFT";
    private string _labelBackward = "RIGHT";
    private string _labelRollLeft = "DOWN";
    private string _labelRollRight = "UP";

    private static string CompassLabel(int deg)
    {
        deg = ((deg % 360) + 360) % 360;
        if (deg >= 315 || deg <= 44) return "LEFT";
        if (deg >= 45 && deg <= 134) return "UP";
        if (deg >= 135 && deg <= 224) return "RIGHT";
        return "DOWN";
    }

    private void UpdateCompassLabels()
    {
        int yaw = currentCaptureYaw;
        _labelForward   = CompassLabel(yaw);
        _labelBackward  = CompassLabel(yaw + 180);
        _labelRollLeft  = CompassLabel(yaw - 90);
        _labelRollRight = CompassLabel(yaw + 90);
    }

    // ========================================================================
    //                  CAPTURE PROGRESS
    // ========================================================================

    private void UpdateCaptureProgress()
    {
        int fwdTotal   = (int)forwardStopAngle + 1;
        int bwdTotal   = Mathf.Abs((int)backwardStopAngle) + 1;
        int leftTotal  = (int)rollLeftStopAngle + 1;
        int rightTotal = Mathf.Abs((int)rollRightStopAngle) + 1;

        switch (currentPhase)
        {
            case CapturePhase.PitchForward:
                SetDirectionProgress(forwardFramesCaptured, fwdTotal);
                SetProgressText(_labelForward, forwardFramesCaptured, fwdTotal, false); break;
            case CapturePhase.ReturnToZero:
                SetDirectionProgress(1, 1);
                if (captureProgressText != null)
                    captureProgressText.text = DisplayCaptureYaw + "\u00B0\n" + (_returnToZeroReached ? "STABILISING" : "MOVE TO ZERO");
                break;
            case CapturePhase.PitchBackward:
                SetDirectionProgress(backwardFramesCaptured, bwdTotal);
                SetProgressText(_labelBackward, backwardFramesCaptured, bwdTotal, false); break;
            case CapturePhase.RollLeft:
                SetDirectionProgress(rollLeftFramesCaptured, leftTotal);
                SetProgressText(_labelRollLeft, rollLeftFramesCaptured, leftTotal, false); break;
            case CapturePhase.RollRight:
                SetDirectionProgress(rollRightFramesCaptured, rightTotal);
                SetProgressText(_labelRollRight, rollRightFramesCaptured, rightTotal, false); break;
            case CapturePhase.Complete:
                SetDirectionProgress(1, 1);
                if (captureProgressText != null)
                    captureProgressText.text = DisplayCaptureYaw + "\u00B0\n" + (continuousCapture ? "DONE" : "ALL\nDONE");
                break;
            case CapturePhase.WaitingForYaw:
                if (directionProgressSlider != null) { directionProgressSlider.minValue = 0; directionProgressSlider.maxValue = 1; directionProgressSlider.value = 0; }
                if (captureProgressText != null)
                    captureProgressText.text = continuousCapture ? "NEXT\n" + DisplayCaptureYaw + "\u00B0" : "ROTATE TO\n" + DisplayCaptureYaw + "\u00B0";
                break;
            case CapturePhase.WaitingForEnter:
                if (directionProgressSlider != null) { directionProgressSlider.minValue = 0; directionProgressSlider.maxValue = 1; directionProgressSlider.value = 0; }
                if (captureProgressText != null) captureProgressText.text = DisplayCaptureYaw + "\u00B0\nPRESS ENTER";
                break;
            default:
                if (directionProgressSlider != null) { directionProgressSlider.minValue = 0; directionProgressSlider.maxValue = 1; directionProgressSlider.value = 0; }
                if (captureProgressText != null) captureProgressText.text = "";
                break;
        }
    }

    private void SetDirectionProgress(int current, int total)
    {
        if (directionProgressSlider == null) return;
        directionProgressSlider.minValue = 0; directionProgressSlider.maxValue = total; directionProgressSlider.value = current;
    }

    private void SetProgressText(string dirLabel, int current, int total, bool done)
    {
        if (captureProgressText == null) return;
        string yawLine = DisplayCaptureYaw + "\u00B0";
        captureProgressText.text = done ? yawLine + "\n" + dirLabel + "\nDONE" : yawLine + "\n" + dirLabel + "\n" + current + " of " + total;
    }

    // ========================================================================
    //                  RECORDING INDICATOR
    // ========================================================================

    private void UpdateRecordingIndicator()
    {
        if (recordingIndicatorImage == null) return;
        bool active = isRecording || isWaitingForYaw || _isWaitingForEnter;
        if (active)
        {
            float t = (Mathf.Sin(Time.time * (2f * Mathf.PI / recordingPulseTime)) + 1f) * 0.5f;
            recordingIndicatorImage.color = new Color(1f, 0f, 0f, t);
        }
        else recordingIndicatorImage.color = new Color(1f, 0f, 0f, 1f);
    }

    // ========================================================================
    //                  CAPTURE PULSE IMAGES
    // ========================================================================

    private static readonly Color PULSE_BLUE  = new Color(0f, 0x96 / 255f, 1f, 1f);
    private static readonly Color PULSE_GREEN = new Color(0f, 1f, 0f, 1f);
    private static readonly Color PULSE_RED   = new Color(1f, 0f, 0f, 1f);

    private void UpdateCapturePulseImages()
    {
        if (capturePulseImageA == null && capturePulseImageB == null) return;
        Color color; float alpha;
        bool capturing = isRecording && (currentPhase == CapturePhase.PitchForward || currentPhase == CapturePhase.PitchBackward || currentPhase == CapturePhase.RollLeft || currentPhase == CapturePhase.RollRight);
        bool inReturnToZero = isRecording && currentPhase == CapturePhase.ReturnToZero;
        bool directionComplete = isRecording && currentPhase == CapturePhase.Complete;
        bool waiting = isWaitingForYaw || _isWaitingForEnter;

        if (capturing)
        {
            bool yawOK = IsYawInTolerance(); bool offAxisOK; float progress = 0f;
            switch (currentPhase)
            {
                case CapturePhase.PitchForward:
                    { int total = (int)forwardStopAngle+1; offAxisOK = Roll >= -rollTolerance && Roll <= rollTolerance; bool inRange = Pitch >= 0f && Pitch <= forwardStopAngle; progress = total > 0 ? (float)forwardFramesCaptured/total : 0f; color = (!yawOK||!offAxisOK||!inRange)?PULSE_RED:PULSE_GREEN; alpha = (!yawOK||!offAxisOK||!inRange)?1f:0.2f+0.8f*progress; break; }
                case CapturePhase.PitchBackward:
                    { int total = Mathf.Abs((int)backwardStopAngle)+1; offAxisOK = Roll >= -rollTolerance && Roll <= rollTolerance; bool inRange = Pitch <= 0f && Pitch >= backwardStopAngle; progress = total > 0 ? (float)backwardFramesCaptured/total : 0f; color = (!yawOK||!offAxisOK||!inRange)?PULSE_RED:PULSE_GREEN; alpha = (!yawOK||!offAxisOK||!inRange)?1f:0.2f+0.8f*progress; break; }
                case CapturePhase.RollLeft:
                    { int total = (int)rollLeftStopAngle+1; offAxisOK = Pitch >= -pitchTolerance && Pitch <= pitchTolerance; bool inRange = Roll >= 0f && Roll <= rollLeftStopAngle; progress = total > 0 ? (float)rollLeftFramesCaptured/total : 0f; color = (!yawOK||!offAxisOK||!inRange)?PULSE_RED:PULSE_GREEN; alpha = (!yawOK||!offAxisOK||!inRange)?1f:0.2f+0.8f*progress; break; }
                case CapturePhase.RollRight:
                    { int total = Mathf.Abs((int)rollRightStopAngle)+1; offAxisOK = Pitch >= -pitchTolerance && Pitch <= pitchTolerance; bool inRange = Roll <= 0f && Roll >= rollRightStopAngle; progress = total > 0 ? (float)rollRightFramesCaptured/total : 0f; color = (!yawOK||!offAxisOK||!inRange)?PULSE_RED:PULSE_GREEN; alpha = (!yawOK||!offAxisOK||!inRange)?1f:0.2f+0.8f*progress; break; }
                default: color = PULSE_GREEN; alpha = 0.2f; break;
            }
        }
        else if (inReturnToZero)
        { bool atZero = Mathf.Abs(Pitch) <= returnToZeroTolerance && Mathf.Abs(Roll) <= returnToZeroTolerance; color = atZero ? PULSE_GREEN : PULSE_RED; alpha = 1f; }
        else if (directionComplete || waiting)
        { if (isWaitingForYaw && IsYawExactMatch()) { color = PULSE_GREEN; alpha = 0.2f; } else { color = PULSE_RED; alpha = 1f; } }
        else
        { _capturePulseTimer += Time.deltaTime * capturePulseSpeed; float t = Mathf.PingPong(_capturePulseTimer, 1f); alpha = Mathf.Lerp(capturePulseMinAlpha, 1f, t); color = PULSE_BLUE; }

        color.a = alpha;
        if (capturePulseImageA != null) capturePulseImageA.color = color;
        if (capturePulseImageB != null) capturePulseImageB.color = color;
    }

    // ========================================================================
    //                  DROPDOWN
    // ========================================================================

    private void SetupYawDropdown()
    {
        if (yawDropdown == null) return;
        yawDropdown.onValueChanged.RemoveListener(OnYawDropdownChanged);
        yawDropdown.ClearOptions();
        List<string> options = new List<string>();
        foreach (int yaw in _yawAngles)
        {
            float d = (yaw + YawDisplayOffset) % 360f; if (d < 0f) d += 360f;
            options.Add(d.ToString("F0") + " Degree");
        }
        yawDropdown.AddOptions(options);
        yawDropdown.value = 0; currentCaptureYaw = 0; currentSliderIndex = 0;
        UpdateCompassLabels();
        yawDropdown.onValueChanged.AddListener(OnYawDropdownChanged);
    }

    private void OnYawDropdownChanged(int index)
    {
        if (isRecording || isWaitingForYaw || _isWaitingForEnter) return;
        if (index < 0 || index >= _yawAngles.Length) return;
        currentSliderIndex = index; currentCaptureYaw = _yawAngles[index];
        UpdateCompassLabels(); LoadSliderCountsFromDisk(); CheckFolderExists();
        captureStatus = DisplayCaptureYaw + "\u00B0 SELECTED PRESS ENTER";
    }

    public void YawBack()
    {
        if (isRecording || isWaitingForYaw || _isWaitingForEnter) return;
        if (yawDropdown == null || _yawAngles.Length == 0) return;
        int newIndex = currentSliderIndex - 1; if (newIndex < 0) newIndex = _yawAngles.Length - 1;
        yawDropdown.value = newIndex;
    }

    public void YawFront()
    {
        if (isRecording || isWaitingForYaw || _isWaitingForEnter) return;
        if (yawDropdown == null || _yawAngles.Length == 0) return;
        int newIndex = currentSliderIndex + 1; if (newIndex >= _yawAngles.Length) newIndex = 0;
        yawDropdown.value = newIndex;
    }

    // ========================================================================
    //                  DIRECTION DROPDOWN
    // ========================================================================

    private void SetupDirectionDropdown()
    {
        if (directionDropdown == null) return;
        directionDropdown.ClearOptions();
        directionDropdown.AddOptions(new List<string>(_directionNames));
        directionDropdown.value = 0; _currentDirectionIndex = 0;
        directionDropdown.onValueChanged.AddListener(OnDirectionDropdownChanged);
    }

    private void OnDirectionDropdownChanged(int index)
    {
        if (index < 0 || index >= _directionFolders.Length) return;
        _currentDirectionIndex = index; UpdateDirectionStatus();
    }

    public void DirectionBack()
    {
        if (directionDropdown == null) return;
        int newIndex = _currentDirectionIndex - 1; if (newIndex < 0) newIndex = _directionFolders.Length - 1;
        directionDropdown.value = newIndex;
    }

    public void DirectionFront()
    {
        if (directionDropdown == null) return;
        int newIndex = _currentDirectionIndex + 1; if (newIndex >= _directionFolders.Length) newIndex = 0;
        directionDropdown.value = newIndex;
    }

    public void ClearSelectedDirectionFootage()
    {
        if (isRecording || isWaitingForYaw) return;
        string dirPath = GetCurrentDirectionPath();
        if (string.IsNullOrEmpty(dirPath) || !Directory.Exists(dirPath)) { captureStatus = DisplayCaptureYaw + "\u00B0 " + _directionNames[_currentDirectionIndex] + " No footage"; return; }
        int deleted = 0;
        try { string[] files = Directory.GetFiles(dirPath, "*.jpg"); foreach (string file in files) try { File.Delete(file); deleted++; } catch { } } catch { }
        string dir = _directionFolders[_currentDirectionIndex];
        switch (dir)
        {
            case "forward":  forwardFramesCaptured  = 0; Slider fwd  = GetForwardSlider(currentCaptureYaw);  if (fwd  != null) fwd.value  = 0; break;
            case "backward": backwardFramesCaptured = 0; Slider bwd  = GetBackwardSlider(currentCaptureYaw); if (bwd  != null) bwd.value  = 0; break;
            case "left":     rollLeftFramesCaptured = 0; Slider left = GetLeftSlider(currentCaptureYaw);     if (left != null) left.value = 0; break;
            case "right":    rollRightFramesCaptured= 0; Slider right= GetRightSlider(currentCaptureYaw);    if (right!= null) right.value= 0; break;
        }
        captureStatus = "CLEARED " + DisplayCaptureYaw + "\u00B0 " + _directionNames[_currentDirectionIndex] + " " + deleted + " frames";
        OnFootageCleared?.Invoke();
    }

    private string GetCurrentDirectionPath()
    {
        string yawFolder = GetYawFolderPath(); string dir = _directionFolders[_currentDirectionIndex];
        switch (dir)
        {
            case "forward":  return Path.Combine(yawFolder, "pitch", "forward");
            case "backward": return Path.Combine(yawFolder, "pitch", "backward");
            case "left":     return Path.Combine(yawFolder, "roll",  "left");
            case "right":    return Path.Combine(yawFolder, "roll",  "right");
            default: return null;
        }
    }

    private void UpdateDirectionStatus()
    {
        string dirPath = GetCurrentDirectionPath();
        int count = 0;
        if (!string.IsNullOrEmpty(dirPath) && Directory.Exists(dirPath)) count = CountJpgFiles(dirPath);
        captureStatus = DisplayCaptureYaw + "\u00B0 " + _directionNames[_currentDirectionIndex] + " " + count + " frames";
    }

    private void LoadSliderCountsFromDisk()
    {
        string yawFolder = GetYawFolderPath();
        forwardFramesCaptured  = CountJpgFiles(Path.Combine(yawFolder, "pitch", "forward"));
        backwardFramesCaptured = CountJpgFiles(Path.Combine(yawFolder, "pitch", "backward"));
        rollLeftFramesCaptured = CountJpgFiles(Path.Combine(yawFolder, "roll",  "left"));
        rollRightFramesCaptured= CountJpgFiles(Path.Combine(yawFolder, "roll",  "right"));

        int fT=(int)forwardStopAngle+1, bT=Mathf.Abs((int)backwardStopAngle)+1, lT=(int)rollLeftStopAngle+1, rT=Mathf.Abs((int)rollRightStopAngle)+1;
        Slider fwd=GetForwardSlider(currentCaptureYaw); Slider bwd=GetBackwardSlider(currentCaptureYaw); Slider left=GetLeftSlider(currentCaptureYaw); Slider right=GetRightSlider(currentCaptureYaw);
        if (fwd  != null) { fwd.minValue  = 0; fwd.maxValue  = fT; fwd.value  = forwardFramesCaptured;  }
        if (bwd  != null) { bwd.minValue  = 0; bwd.maxValue  = bT; bwd.value  = backwardFramesCaptured; }
        if (left != null) { left.minValue = 0; left.maxValue = lT; left.value = rollLeftFramesCaptured; }
        if (right!= null) { right.minValue= 0; right.maxValue= rT; right.value= rollRightFramesCaptured;}
    }

    private void RefreshAllSlidersFromDisk()
    {
        int fT=(int)forwardStopAngle+1, bT=Mathf.Abs((int)backwardStopAngle)+1, lT=(int)rollLeftStopAngle+1, rT=Mathf.Abs((int)rollRightStopAngle)+1;
        foreach (int yaw in _yawAngles)
        {
            string yawFolder = GetYawFolderPath(yaw);
            int fC=CountJpgFiles(Path.Combine(yawFolder,"pitch","forward")), bC=CountJpgFiles(Path.Combine(yawFolder,"pitch","backward")), lC=CountJpgFiles(Path.Combine(yawFolder,"roll","left")), rC=CountJpgFiles(Path.Combine(yawFolder,"roll","right"));
            Slider fwd=GetForwardSlider(yaw); Slider bwd=GetBackwardSlider(yaw); Slider left=GetLeftSlider(yaw); Slider right=GetRightSlider(yaw);
            if (fwd  != null) { fwd.minValue  = 0; fwd.maxValue  = fT; fwd.value  = Mathf.Min(fC,fT); }
            if (bwd  != null) { bwd.minValue  = 0; bwd.maxValue  = bT; bwd.value  = Mathf.Min(bC,bT); }
            if (left != null) { left.minValue = 0; left.maxValue = lT; left.value = Mathf.Min(lC,lT); }
            if (right!= null) { right.minValue= 0; right.maxValue= rT; right.value= Mathf.Min(rC,rT); }
            if (yaw == currentCaptureYaw) { forwardFramesCaptured=fC; backwardFramesCaptured=bC; rollLeftFramesCaptured=lC; rollRightFramesCaptured=rC; }
        }
    }

    private int CountJpgFiles(string directory)
    {
        if (!Directory.Exists(directory)) return 0;
        try { return Directory.GetFiles(directory, "*.jpg").Length; } catch { return 0; }
    }

    private void UpdateDropdownToCurrentYaw()
    {
        if (yawDropdown != null && currentSliderIndex >= 0 && currentSliderIndex < yawDropdown.options.Count)
            yawDropdown.SetValueWithoutNotify(currentSliderIndex);
    }

    // ========================================================================
    //                  FOLDER
    // ========================================================================

    private string GetYawFolderPath(int yawAngle)
    {
        string basePath = string.IsNullOrEmpty(saveLocation) ? Path.Combine(Application.persistentDataPath, rootFolderName) : Path.Combine(saveLocation, rootFolderName);
        return Path.Combine(basePath, yawAngle + "_degree_yaw");
    }

    private string GetYawFolderPath() => GetYawFolderPath(currentCaptureYaw);

    private void CheckFolderExists()
    {
        string folderPath = GetYawFolderPath(); bool exists = Directory.Exists(folderPath);
        if (folderStatusText != null) folderStatusText.text = exists ? DisplayCaptureYaw + " EXISTS (CLEAR)" : DisplayCaptureYaw + " EMPTY (Ready)";
        if (clearButton != null) clearButton.interactable = exists && !isRecording && !isWaitingForYaw;
    }

    private void UpdateOverallProgress()
    {
        int captured = 0;
        foreach (int yaw in _yawAngles) if (Directory.Exists(GetYawFolderPath(yaw))) captured++;
        totalYawsCaptured = captured;
        overallProgress = captured + "/" + totalYawsToCapture + " YAW captured";
        if (overallProgressText != null) overallProgressText.text = overallProgress;
    }

    public void ClearSelectedYawFolder()
    {
        if (isRecording || isWaitingForYaw) return;
        string folderPath = GetYawFolderPath();
        if (Directory.Exists(folderPath)) try { Directory.Delete(folderPath, true); captureStatus = "CLEARED " + DisplayCaptureYaw; } catch (Exception e) { captureStatus = "ERROR: " + e.Message; }
        ResetCurrentSliders(); CheckFolderExists(); UpdateOverallProgress(); OnFootageCleared?.Invoke();
    }

    public void ClearAllFootage()
    {
        if (isRecording || isWaitingForYaw) return;
        int cleared = 0;
        foreach (int yaw in _yawAngles) { string fp = GetYawFolderPath(yaw); if (Directory.Exists(fp)) try { Directory.Delete(fp, true); cleared++; } catch { } }
        InitializeAllSliders(); ResetCurrentSliders(); CheckFolderExists(); UpdateOverallProgress();
        captureStatus = "ALL FOOTAGE CLEARED (" + cleared + " yaw folders deleted)"; OnFootageCleared?.Invoke();
    }

    // ========================================================================
    //                  JOYSTICK
    // ========================================================================

    private void UpdateJoystickWithYawRotation()
    {
        if (joystickDot == null) return;
        float yawRad = (Yaw + visualNorthOffset) * Mathf.Deg2Rad;
        float nP = Mathf.Clamp(Pitch / joystickMaxAngle, -1f, 1f);
        float nR = Mathf.Clamp(Roll  / joystickMaxAngle, -1f, 1f);
        float x = Mathf.Sin(yawRad) * nP - Mathf.Cos(yawRad) * nR;
        float y = Mathf.Cos(yawRad) * nP + Mathf.Sin(yawRad) * nR;
        float mag = Mathf.Sqrt(x * x + y * y); if (mag > 1f) { x /= mag; y /= mag; }
        joystickDot.anchoredPosition = new Vector2(x * joystickRadius, y * joystickRadius);
        if (joystickDirectionIndicator != null) joystickDirectionIndicator.localRotation = Quaternion.Euler(0, 0, -Yaw - visualNorthOffset);
    }

    private bool IsYawInTolerance()
    { float diff = Mathf.Abs(Yaw - currentCaptureYaw); if (diff > 180f) diff = 360f - diff; return diff <= yawTolerance; }

    private bool IsYawExactMatch()
    { float diff = Mathf.Abs(Yaw - currentCaptureYaw); if (diff > 180f) diff = 360f - diff; return diff <= startYawTolerance; }

    // ========================================================================
    //                  FRAME TRACKING
    // ========================================================================

    private void BuildFrameTrackingDisplay(int minDeg, int maxDeg)
    {
        StringBuilder sb = new StringBuilder(); List<int> missingList = new List<int>();
        int captured = 0, missing = 0, total = 0, lineCount = 0;
        Action<int> processD = (d) => { total++; if (_capturedDegrees.Contains(d)) { sb.Append(d+"-Y "); captured++; } else { sb.Append(d+"-N "); missingList.Add(d); missing++; } if (++lineCount >= 10) { sb.Append("\n"); lineCount=0; } };
        if (minDeg <= maxDeg) for (int d = minDeg; d <= maxDeg; d++) processD(d);
        else for (int d = minDeg; d >= maxDeg; d--) processD(d);
        frameTrackingDisplay = sb.ToString().Trim(); totalExpectedFrames = total; totalCapturedFrames = captured; totalMissingFrames = missing;
        if (missingList.Count > 0) { StringBuilder ms = new StringBuilder("MISSING ("+missing+"): "); for (int i=0;i<missingList.Count&&i<15;i++){if(i>0)ms.Append(", ");ms.Append(missingList[i]);} if(missingList.Count>15)ms.Append("..."); missingFramesDisplay=ms.ToString(); }
        else missingFramesDisplay = "ALL CAPTURED!";
    }

    // ========================================================================
    //                  DATA PROCESSING — IMU (UNCHANGED)
    // ========================================================================

    private void ProcessData()
    {
        if (!_newData) return;
        float qw,qx,qy,qz,gx,gy,gz,ax,ay,az;
        lock (_dataLock) { qw=_tQw;qx=_tQx;qy=_tQy;qz=_tQz;gx=_tGx;gy=_tGy;gz=_tGz;ax=_tAx;ay=_tAy;az=_tAz;_newData=false; }
        QuatW=qw;QuatX=qx;QuatY=qy;QuatZ=qz;GyroX=gx;GyroY=gy;GyroZ=gz;AccelX=ax;AccelY=ay;AccelZ=az;
        _sensorQuat = new Quaternion(qx,qy,qz,qw);
        _unityQuat  = new Quaternion(_sensorQuat.y,-_sensorQuat.x,_sensorQuat.z,_sensorQuat.w);
        _calibratedQuat = IsCalibrated ? _calibrationQuat*_unityQuat : _unityQuat;
        float yaw,pitch,roll; ExtractEuler(_calibratedQuat,out yaw,out pitch,out roll);
        RawYaw=yaw;RawPitch=pitch;RawRoll=roll;
        if(InvertYaw)yaw=-yaw;if(InvertPitch)pitch=-pitch;if(InvertRoll)roll=-roll;
        yaw+=YawOffset;pitch+=PitchOffset;roll+=RollOffset;
        while(yaw<0f)yaw+=360f;while(yaw>=360f)yaw-=360f;
        if(!_yawInitialized){_lastStableYaw=yaw;_neutralYaw=yaw;_lastStablePitch=pitch;_lastStableRoll=roll;_yawJumpCount=0;_pitchJumpCount=0;_rollJumpCount=0;_bufferIndex=0;_bufferFilled=0;_yawInitialized=true;}
        if(enableFilters)
        {
            float yawDiff=yaw-_lastStableYaw;if(yawDiff>180f)yawDiff-=360f;if(yawDiff<-180f)yawDiff+=360f;
            if(Mathf.Abs(yawDiff)>yawJumpFilter){_yawJumpCount++;if(_yawJumpCount>=yawJumpConfirmFrames){_lastStableYaw=yaw;_yawJumpCount=0;}else yaw=_lastStableYaw;}else{_lastStableYaw=yaw;_yawJumpCount=0;}
            float pD=pitch-_lastStablePitch;if(Mathf.Abs(pD)>pitchRollJumpFilter){_pitchJumpCount++;if(_pitchJumpCount>=yawJumpConfirmFrames){_lastStablePitch=pitch;_pitchJumpCount=0;}else pitch=_lastStablePitch;}else{_lastStablePitch=pitch;_pitchJumpCount=0;}
            float rD=roll-_lastStableRoll;if(Mathf.Abs(rD)>pitchRollJumpFilter){_rollJumpCount++;if(_rollJumpCount>=yawJumpConfirmFrames){_lastStableRoll=roll;_rollJumpCount=0;}else roll=_lastStableRoll;}else{_lastStableRoll=roll;_rollJumpCount=0;}
            if(Mathf.Abs(pitch)<yawFreezeAngle&&Mathf.Abs(roll)<yawFreezeAngle)_neutralYaw=yaw;else yaw=_neutralYaw;
            float dLT=10f,dLR=0.005f;if(Mathf.Abs(pitch)<dLT&&Mathf.Abs(roll)<dLT){_pitchDrift+=(pitch-_pitchDrift)*dLR;_rollDrift+=(roll-_rollDrift)*dLR;}pitch-=_pitchDrift;roll-=_rollDrift;
        }
        else{_lastStableYaw=yaw;_lastStablePitch=pitch;_lastStableRoll=roll;_neutralYaw=yaw;}
        if(roll>180f)roll-=360f;
        int bufSize=Mathf.Clamp(stabilizationFrames,1,10);
        _yawBuffer[_bufferIndex]=yaw;_pitchBuffer[_bufferIndex]=pitch;_rollBuffer[_bufferIndex]=roll;
        _bufferIndex=(_bufferIndex+1)%bufSize;if(_bufferFilled<bufSize)_bufferFilled++;
        int count=Mathf.Min(_bufferFilled,bufSize);
        if(count<=1){Yaw=Mathf.Round(yaw*10f)/10f;Pitch=Mathf.Round(pitch*10f)/10f;Roll=Mathf.Round(roll*10f)/10f;}
        else
        {
            float sP=0f,sR=0f;for(int i=0;i<count;i++){sP+=_pitchBuffer[i];sR+=_rollBuffer[i];}Pitch=Mathf.Round(sP/count*10f)/10f;Roll=Mathf.Round(sR/count*10f)/10f;
            float sS=0f,sC=0f;for(int i=0;i<count;i++){float rad=_yawBuffer[i]*Mathf.Deg2Rad;sS+=Mathf.Sin(rad);sC+=Mathf.Cos(rad);}float aY=Mathf.Atan2(sS/count,sC/count)*Mathf.Rad2Deg;if(aY<0f)aY+=360f;Yaw=Mathf.Round(aY*10f)/10f;
        }
        if(clampPitchRoll){Pitch=Mathf.Clamp(Pitch,backwardStopAngle,forwardStopAngle);Roll=Mathf.Clamp(Roll,rollRightStopAngle,rollLeftStopAngle);}
        if(enableYawLock&&isRecording)Yaw=(float)currentCaptureYaw;
        OnAnglesUpdated?.Invoke(Yaw,Pitch,Roll);
        if(targetObject!=null){if(objectSmoothing>0f)_displayQuat=Quaternion.Slerp(_displayQuat,_calibratedQuat,1f-objectSmoothing);else _displayQuat=_calibratedQuat;targetObject.rotation=_displayYawOffset*_displayQuat;}
    }

    private void ExtractEuler(Quaternion q, out float yaw, out float pitch, out float roll)
    {
        float qw=q.w,qx=q.x,qy=q.y,qz=q.z;
        float sinP=Mathf.Clamp(2f*(qw*qx-qy*qz),-1f,1f); pitch=Mathf.Asin(sinP)*Mathf.Rad2Deg; float absSinP=Mathf.Abs(sinP);
        if(absSinP>0.999f){yaw=2f*Mathf.Atan2(qy,qw)*Mathf.Rad2Deg;roll=0f;}
        else
        {
            yaw=Mathf.Atan2(2f*(qw*qy+qx*qz),1f-2f*(qx*qx+qy*qy))*Mathf.Rad2Deg;
            roll=Mathf.Atan2(2f*(qw*qz+qx*qy),1f-2f*(qx*qx+qz*qz))*Mathf.Rad2Deg;
            if(absSinP>0.866f){float bl=Mathf.Clamp01((absSinP-0.866f)/(0.999f-0.866f));float lY=2f*Mathf.Atan2(qy,qw)*Mathf.Rad2Deg;yaw=Mathf.LerpAngle(yaw,lY,bl);roll=Mathf.Lerp(roll,0f,bl);}
        }
    }

    // ========================================================================
    //                  CALIBRATION
    // ========================================================================

    public void Calibrate()
    {
        calibrationOrigin=0f; visualNorthOffset=useProtractorZero?270f:0f; YawDisplayOffset=0f;
        _calibrationQuat=Quaternion.Inverse(_unityQuat); _calibratedQuat=Quaternion.identity;
        ExtractEuler(_calibrationQuat*_unityQuat,out float y,out float p,out float r);
        if(InvertYaw)y=-y;if(InvertPitch)p=-p;if(InvertRoll)r=-r;
        YawOffset=-y+calibrationOrigin;PitchOffset=-p;RollOffset=-r;
        _lastStableYaw=calibrationOrigin;_neutralYaw=calibrationOrigin;_lastStablePitch=0f;_lastStableRoll=0f;_yawJumpCount=0;_pitchJumpCount=0;_rollJumpCount=0;_bufferIndex=0;_bufferFilled=0;_pitchDrift=0f;_rollDrift=0f;_yawInitialized=true;
        Yaw=calibrationOrigin;Pitch=0f;Roll=0f;
        _displayYawOffset=Quaternion.Euler(0f,calibrationOrigin+visualNorthOffset,0f);_displayQuat=Quaternion.identity;
        if(targetObject!=null)targetObject.rotation=Quaternion.Euler(0f,calibrationOrigin+visualNorthOffset,0f);
        IsCalibrated=true;
        if(yawDropdown!=null){yawDropdown.onValueChanged.RemoveListener(OnYawDropdownChanged);yawDropdown.ClearOptions();List<string>opts=new List<string>();foreach(int yaw2 in _yawAngles){float d=(yaw2+YawDisplayOffset)%360f;if(d<0f)d+=360f;opts.Add(d.ToString("F0")+" Degree");}yawDropdown.AddOptions(opts);yawDropdown.value=0;yawDropdown.onValueChanged.AddListener(OnYawDropdownChanged);currentSliderIndex=0;currentCaptureYaw=0;UpdateCompassLabels();}
        CheckFolderExists();UpdateOverallProgress();LoadSliderCountsFromDisk();OnCalibrated?.Invoke();
    }

    public void CalibrateYaw()
    {
        _calibrationQuat=Quaternion.Inverse(_unityQuat);_calibratedQuat=Quaternion.identity;
        ExtractEuler(_calibrationQuat*_unityQuat,out float y,out float p,out float r);
        if(InvertYaw)y=-y;if(InvertPitch)p=-p;if(InvertRoll)r=-r;
        float tY=(float)currentCaptureYaw;YawOffset=-y+tY;PitchOffset=-p;RollOffset=-r;
        _lastStableYaw=tY;_neutralYaw=tY;_lastStablePitch=0f;_lastStableRoll=0f;_yawJumpCount=0;_pitchJumpCount=0;_rollJumpCount=0;_bufferIndex=0;_bufferFilled=0;_pitchDrift=0f;_rollDrift=0f;_yawInitialized=true;
        Yaw=tY;Pitch=0f;Roll=0f;
        Quaternion yawRot=Quaternion.Euler(0f,tY+visualNorthOffset,0f);_displayYawOffset=yawRot;_displayQuat=Quaternion.identity;if(targetObject!=null)targetObject.rotation=yawRot;
        IsCalibrated=true;CheckFolderExists();UpdateOverallProgress();LoadSliderCountsFromDisk();OnCalibrated?.Invoke();
    }

    public void ResetCalibration()
    {
        _calibrationQuat=Quaternion.identity;YawOffset=PitchOffset=RollOffset=0f;IsCalibrated=false;_yawInitialized=false;
        _yawJumpCount=0;_pitchJumpCount=0;_rollJumpCount=0;_bufferIndex=0;_bufferFilled=0;_pitchDrift=0f;_rollDrift=0f;_displayYawOffset=Quaternion.identity;
    }

    // ========================================================================
    //                  CAPTURE CARD
    // ========================================================================

    private void InitializeCaptureCard()
    {
        if(captureDisplay==null)return;
        string found=null;foreach(var d in WebCamTexture.devices)if(d.name==captureDeviceName)found=d.name;
        if(found==null)return;
        _camTex=new WebCamTexture(found,captureWidth,captureHeight,captureFPS);
        captureDisplay.texture=_camTex;captureDisplay.material.mainTexture=_camTex;_camTex.Play();
        _captureTex=new Texture2D(captureWidth,captureHeight,TextureFormat.RGB24,false);
    }

    private void StopCaptureCard(){if(_camTex!=null&&_camTex.isPlaying)_camTex.Stop();}

    // ========================================================================
    //                  CAPTURE
    // ========================================================================

    public void StartCapture()
    {
        if(isRecording||isWaitingForYaw||_isWaitingForEnter)return;
        if(_camTex==null||!_camTex.isPlaying){captureStatus="NO CAPTURE DEVICE!";return;}
        if(yawDropdown!=null)yawDropdown.interactable=false;if(yawBackButton!=null)yawBackButton.interactable=false;if(yawFrontButton!=null)yawFrontButton.interactable=false;
        if(directionDropdown!=null)directionDropdown.interactable=false;if(directionBackButton!=null)directionBackButton.interactable=false;if(directionFrontButton!=null)directionFrontButton.interactable=false;
        if(clearButton!=null)clearButton.interactable=false;if(clearDirectionButton!=null)clearDirectionButton.interactable=false;
        if(IsYawExactMatch()){if(requireEnterPerYaw){_isWaitingForEnter=true;currentPhase=CapturePhase.WaitingForEnter;captureStatus=DisplayCaptureYaw+"\u00B0 MATCHED PRESS ENTER";}else StartCaptureForCurrentYaw();}
        else{isWaitingForYaw=true;currentPhase=CapturePhase.WaitingForYaw;captureStatus="ROTATE TO "+DisplayCaptureYaw+"\u00B0";}
    }

    private void StartCaptureForCurrentYaw()
    {
        currentSessionPath=GetYawFolderPath();
        forwardPath=Path.Combine(currentSessionPath,"pitch","forward");backwardPath=Path.Combine(currentSessionPath,"pitch","backward");
        rollLeftPath=Path.Combine(currentSessionPath,"roll","left");rollRightPath=Path.Combine(currentSessionPath,"roll","right");
        ClearDirectoryFiles(forwardPath);ClearDirectoryFiles(backwardPath);ClearDirectoryFiles(rollLeftPath);ClearDirectoryFiles(rollRightPath);
        Directory.CreateDirectory(forwardPath);Directory.CreateDirectory(backwardPath);Directory.CreateDirectory(rollLeftPath);Directory.CreateDirectory(rollRightPath);
        fileNamePrefix=currentCaptureYaw+"_degree";framesCaptured=0;forwardFramesCaptured=0;backwardFramesCaptured=0;rollLeftFramesCaptured=0;rollRightFramesCaptured=0;
        _capturedDegrees.Clear();if(strictIncremental)_nextExpectedDeg=0;
        Slider fwd=GetForwardSlider(currentCaptureYaw);Slider bwd=GetBackwardSlider(currentCaptureYaw);Slider left=GetLeftSlider(currentCaptureYaw);Slider right=GetRightSlider(currentCaptureYaw);
        if(fwd!=null)fwd.value=0;if(bwd!=null)bwd.value=0;if(left!=null)left.value=0;if(right!=null)right.value=0;
        currentPhase=CapturePhase.PitchForward;isRecording=true;isWaitingForYaw=false;
        BuildFrameTrackingDisplay(0,(int)forwardStopAngle);captureStatus=DisplayCaptureYaw+"\u00B0 START "+_labelForward;
        OnFootageCleared?.Invoke();OnRecordingStarted?.Invoke();OnPhaseChanged?.Invoke("forward");
    }

    private void ClearDirectoryFiles(string dirPath)
    {
        if(!Directory.Exists(dirPath))return;
        try{string[]files=Directory.GetFiles(dirPath,"*.jpg");foreach(string file in files)try{File.Delete(file);}catch{}}catch{}
    }

    private void UpdateCapture()
    {
        bool yawOK=IsYawInTolerance(),rollOK=Roll>=-rollTolerance&&Roll<=rollTolerance,pitchOK=Pitch>=-pitchTolerance&&Pitch<=pitchTolerance;
        switch(currentPhase)
        {
            case CapturePhase.PitchForward:  CaptureForward(yawOK,rollOK);  break;
            case CapturePhase.ReturnToZero:  UpdateReturnToZero();           break;
            case CapturePhase.PitchBackward: CaptureBackward(yawOK,rollOK); break;
            case CapturePhase.RollLeft:      CaptureRollLeft(yawOK,pitchOK);break;
            case CapturePhase.RollRight:     CaptureRollRight(yawOK,pitchOK);break;
        }
    }

    private void StartReturnToZero(CapturePhase nextPhase,string nextLabel,bool checkPitch)
    {
        currentPhase=CapturePhase.ReturnToZero;_nextPhaseAfterReturn=nextPhase;_nextDirectionLabel=nextLabel;_returnCheckPitch=checkPitch;_returnToZeroReached=false;_returnToZeroStableTimer=0f;
    }

    private void UpdateReturnToZero()
    {
        float pA=Mathf.Abs(Pitch),rA=Mathf.Abs(Roll),primA=_returnCheckPitch?pA:rA;
        bool bothAtZero=pA<=returnToZeroTolerance&&rA<=returnToZeroTolerance;
        if(returnToZeroImage!=null){float maxA=_returnCheckPitch?Mathf.Max(forwardStopAngle,Mathf.Abs(backwardStopAngle)):Mathf.Max(rollLeftStopAngle,Mathf.Abs(rollRightStopAngle));float t=Mathf.Clamp01(primA/maxA);returnToZeroImage.color=Color.Lerp(new Color(0x36/255f,0xE0/255f,0x00/255f,1f),new Color(0xE0/255f,0x00/255f,0x00/255f,1f),t);}
        if(bothAtZero){if(!_returnToZeroReached){_returnToZeroReached=true;_returnToZeroStableTimer=0f;}_returnToZeroStableTimer+=Time.deltaTime;captureStatus="AT ZERO STABILISING";if(_returnToZeroStableTimer>=returnToZeroStableTime){if(returnToZeroImage!=null)returnToZeroImage.color=new Color(0x36/255f,0xE0/255f,0x00/255f,1f);currentPhase=_nextPhaseAfterReturn;captureStatus="START "+_nextDirectionLabel;string dStr="";switch(_nextPhaseAfterReturn){case CapturePhase.PitchBackward:dStr="backward";break;case CapturePhase.RollLeft:dStr="left";break;case CapturePhase.RollRight:dStr="right";break;}if(!string.IsNullOrEmpty(dStr))OnPhaseChanged?.Invoke(dStr);}}
        else{_returnToZeroReached=false;_returnToZeroStableTimer=0f;captureStatus="MOVE TO ZERO";}
    }

    private void CaptureForward(bool yawOK,bool rollOK)
    {
        int total=(int)forwardStopAngle+1,deg=Mathf.RoundToInt(Pitch);
        if(yawOK&&rollOK&&deg>=0&&deg<=(int)forwardStopAngle&&!_capturedDegrees.Contains(deg)){if(!strictIncremental||deg==_nextExpectedDeg){SaveFrame(forwardPath,"temp_"+deg+".jpg",deg,"forward");_capturedDegrees.Add(deg);forwardFramesCaptured++;framesCaptured++;if(strictIncremental)_nextExpectedDeg=deg+1;}}
        BuildFrameTrackingDisplay(0,(int)forwardStopAngle);
        float yawDiff=Mathf.Abs(Yaw-currentCaptureYaw);if(yawDiff>180f)yawDiff=360f-yawDiff;
        string status="[YAW "+DisplayCaptureYaw+"] [1/4] FWD "+forwardFramesCaptured+"/"+total;
        if(!yawOK)status+=" | YAW DRIFT! Now:"+DisplayYaw.ToString("F0");else if(!rollOK)status+=" | ROCK:"+Roll.ToString("F0");else if(strictIncremental&&deg!=_nextExpectedDeg&&deg>=0)status+=" | NEED:"+_nextExpectedDeg+" NOW:"+deg;else status+=" | TILT:"+deg;
        captureStatus=status;
        if(forwardFramesCaptured>=total){RenameForward();lastForwardFrameNumber=forwardFramesCaptured;_capturedDegrees.Clear();if(strictIncremental)_nextExpectedDeg=0;BuildFrameTrackingDisplay(0,(int)backwardStopAngle);if(waitForReturnToZero)StartReturnToZero(CapturePhase.PitchBackward,_labelBackward,true);else{currentPhase=CapturePhase.PitchBackward;OnPhaseChanged?.Invoke("backward");}}
    }

    private void CaptureBackward(bool yawOK,bool rollOK)
    {
        int total=Mathf.Abs((int)backwardStopAngle)+1,deg=Mathf.RoundToInt(Pitch);
        if(yawOK&&rollOK&&deg<=0&&deg>=(int)backwardStopAngle&&!_capturedDegrees.Contains(deg)){if(!strictIncremental||deg==_nextExpectedDeg){int fN=lastForwardFrameNumber+Mathf.Abs(deg);SaveFrame(backwardPath,fileNamePrefix+"_"+fN+".jpg",deg,"backward");_capturedDegrees.Add(deg);backwardFramesCaptured++;framesCaptured++;if(strictIncremental)_nextExpectedDeg=deg-1;}}
        BuildFrameTrackingDisplay(0,(int)backwardStopAngle);
        float yawDiff=Mathf.Abs(Yaw-currentCaptureYaw);if(yawDiff>180f)yawDiff=360f-yawDiff;
        string status="[YAW "+DisplayCaptureYaw+"] [2/4] BACK "+backwardFramesCaptured+"/"+total;
        if(!yawOK)status+=" | ROTATE! Off:"+yawDiff.ToString("F1");else if(!rollOK)status+=" | ROCK:"+Roll.ToString("F0");else if(strictIncremental&&deg!=_nextExpectedDeg&&deg<=0)status+=" | NEED:"+_nextExpectedDeg+" NOW:"+deg;else status+=" | TILT:"+deg;
        captureStatus=status;
        if(backwardFramesCaptured>=total){_capturedDegrees.Clear();if(strictIncremental)_nextExpectedDeg=0;BuildFrameTrackingDisplay(0,(int)rollLeftStopAngle);if(waitForReturnToZero)StartReturnToZero(CapturePhase.RollLeft,_labelRollLeft,true);else{currentPhase=CapturePhase.RollLeft;OnPhaseChanged?.Invoke("left");}}
    }

    private void CaptureRollLeft(bool yawOK,bool pitchOK)
    {
        int total=(int)rollLeftStopAngle+1,deg=Mathf.RoundToInt(Roll);
        if(yawOK&&pitchOK&&deg>=0&&deg<=(int)rollLeftStopAngle&&!_capturedDegrees.Contains(deg)){if(!strictIncremental||deg==_nextExpectedDeg){SaveFrame(rollLeftPath,"temp_"+deg+".jpg",deg,"left");_capturedDegrees.Add(deg);rollLeftFramesCaptured++;framesCaptured++;if(strictIncremental)_nextExpectedDeg=deg+1;}}
        BuildFrameTrackingDisplay(0,(int)rollLeftStopAngle);
        float yawDiff=Mathf.Abs(Yaw-currentCaptureYaw);if(yawDiff>180f)yawDiff=360f-yawDiff;
        string status="[YAW "+DisplayCaptureYaw+"] [3/4] LEFT "+rollLeftFramesCaptured+"/"+total;
        if(!yawOK)status+=" | ROTATE! Off:"+yawDiff.ToString("F1");else if(!pitchOK)status+=" | TILT:"+Pitch.ToString("F0");else if(strictIncremental&&deg!=_nextExpectedDeg&&deg>=0)status+=" | NEED:"+_nextExpectedDeg+" NOW:"+deg;else status+=" | ROCK:"+deg;
        captureStatus=status;
        if(rollLeftFramesCaptured>=total){RenameRollLeft();lastRollLeftFrameNumber=rollLeftFramesCaptured;_capturedDegrees.Clear();if(strictIncremental)_nextExpectedDeg=0;BuildFrameTrackingDisplay(0,(int)rollRightStopAngle);if(waitForReturnToZero)StartReturnToZero(CapturePhase.RollRight,_labelRollRight,false);else{currentPhase=CapturePhase.RollRight;OnPhaseChanged?.Invoke("right");}}
    }

    private void CaptureRollRight(bool yawOK,bool pitchOK)
    {
        int total=Mathf.Abs((int)rollRightStopAngle)+1,deg=Mathf.RoundToInt(Roll);
        if(yawOK&&pitchOK&&deg<=0&&deg>=(int)rollRightStopAngle&&!_capturedDegrees.Contains(deg)){if(!strictIncremental||deg==_nextExpectedDeg){int fN=lastRollLeftFrameNumber+Mathf.Abs(deg);SaveFrame(rollRightPath,fileNamePrefix+"_"+fN+".jpg",deg,"right");_capturedDegrees.Add(deg);rollRightFramesCaptured++;framesCaptured++;if(strictIncremental)_nextExpectedDeg=deg-1;}}
        BuildFrameTrackingDisplay(0,(int)rollRightStopAngle);
        float yawDiff=Mathf.Abs(Yaw-currentCaptureYaw);if(yawDiff>180f)yawDiff=360f-yawDiff;
        string status="[YAW "+DisplayCaptureYaw+"] [4/4] RIGHT "+rollRightFramesCaptured+"/"+total;
        if(!yawOK)status+=" | ROTATE! Off:"+yawDiff.ToString("F1");else if(!pitchOK)status+=" | TILT:"+Pitch.ToString("F0");else if(strictIncremental&&deg!=_nextExpectedDeg&&deg<=0)status+=" | NEED:"+_nextExpectedDeg+" NOW:"+deg;else status+=" | ROCK:"+deg;
        captureStatus=status;
        if(rollRightFramesCaptured>=total)CompleteCurrentYawAndWaitForNext();
    }

    private void CompleteCurrentYawAndWaitForNext()
    {
        isRecording=false;isAutoProgressing=false;isWaitingForYaw=false;_isWaitingForEnter=false;currentPhase=CapturePhase.Complete;
        if(returnToZeroImage!=null)returnToZeroImage.color=new Color(0x36/255f,0xE0/255f,0x00/255f,1f);
        if(yawDropdown!=null)yawDropdown.interactable=true;if(yawBackButton!=null)yawBackButton.interactable=true;if(yawFrontButton!=null)yawFrontButton.interactable=true;
        if(directionDropdown!=null)directionDropdown.interactable=true;if(directionBackButton!=null)directionBackButton.interactable=true;if(directionFrontButton!=null)directionFrontButton.interactable=true;if(clearDirectionButton!=null)clearDirectionButton.interactable=true;
        UpdateOverallProgress();CheckFolderExists();captureStatus=DisplayCaptureYaw+"\u00B0 COMPLETE";OnRecordingStopped?.Invoke(framesCaptured);
        if(continuousCapture)
        {
            int nI=currentSliderIndex+1;
            if(nI>=_yawAngles.Length){captureStatus="ALL YAWS COMPLETE";if(captureProgressText!=null)captureProgressText.text="ALL\nYAWS\nCOMPLETE";if(yawDropdown!=null)yawDropdown.value=0;else{currentSliderIndex=0;currentCaptureYaw=_yawAngles[0];UpdateCompassLabels();LoadSliderCountsFromDisk();CheckFolderExists();}if(returnToZeroImage!=null)returnToZeroImage.color=new Color(0x36/255f,0xE0/255f,0x00/255f,1f);return;}
            if(yawDropdown!=null){yawDropdown.interactable=false;if(yawBackButton!=null)yawBackButton.interactable=false;if(yawFrontButton!=null)yawFrontButton.interactable=false;if(directionDropdown!=null)directionDropdown.interactable=false;if(directionBackButton!=null)directionBackButton.interactable=false;if(directionFrontButton!=null)directionFrontButton.interactable=false;if(clearDirectionButton!=null)clearDirectionButton.interactable=false;yawDropdown.value=nI;}
            else{currentSliderIndex=nI;currentCaptureYaw=_yawAngles[nI];UpdateCompassLabels();LoadSliderCountsFromDisk();CheckFolderExists();}
            isWaitingForYaw=true;currentPhase=CapturePhase.WaitingForYaw;captureStatus="NEXT "+DisplayCaptureYaw+"\u00B0";
            if(returnToZeroImage!=null)returnToZeroImage.color=new Color(0xE0/255f,0x00/255f,0x00/255f,1f);
        }
    }

    private void SaveFrame(string folder,string filename,int degree=0,string direction="")
    {
        if(_camTex==null||_captureTex==null)return;
        _captureTex.SetPixels(_camTex.GetPixels());_captureTex.Apply();
        byte[]jpg=_captureTex.EncodeToJPG(90);string path=Path.Combine(folder,filename);
        if(!string.IsNullOrEmpty(direction))OnFrameCaptured?.Invoke(jpg,degree,direction);
        ThreadPool.QueueUserWorkItem(_=>{ try{File.WriteAllBytes(path,jpg);}catch{} });
    }

    private void RenameForward()
    {
        int max=(int)forwardStopAngle;
        for(int d=0;d<=max;d++){string old=Path.Combine(forwardPath,"temp_"+d+".jpg");string nN=Path.Combine(forwardPath,fileNamePrefix+"_"+(max-d)+".jpg");if(File.Exists(old)){if(File.Exists(nN))File.Delete(nN);File.Move(old,nN);}}
    }

    private void RenameRollLeft()
    {
        int max=(int)rollLeftStopAngle;
        for(int d=0;d<=max;d++){string old=Path.Combine(rollLeftPath,"temp_"+d+".jpg");string nN=Path.Combine(rollLeftPath,fileNamePrefix+"_"+(max-d)+".jpg");if(File.Exists(old)){if(File.Exists(nN))File.Delete(nN);File.Move(old,nN);}}
    }

    public void CancelCapture()
    {
        if(!isRecording&&!isWaitingForYaw&&!_isWaitingForEnter)return;
        isRecording=false;isAutoProgressing=false;isWaitingForYaw=false;_isWaitingForEnter=false;
        if(yawDropdown!=null)yawDropdown.interactable=true;if(yawBackButton!=null)yawBackButton.interactable=true;if(yawFrontButton!=null)yawFrontButton.interactable=true;
        if(directionDropdown!=null)directionDropdown.interactable=true;if(directionBackButton!=null)directionBackButton.interactable=true;if(directionFrontButton!=null)directionFrontButton.interactable=true;if(clearDirectionButton!=null)clearDirectionButton.interactable=true;
        captureStatus="CANCELLED";currentPhase=CapturePhase.None;
        if(returnToZeroImage!=null)returnToZeroImage.color=new Color(0x36/255f,0xE0/255f,0x00/255f,1f);
        CheckFolderExists();UpdateOverallProgress();OnRecordingStopped?.Invoke(framesCaptured);
    }

    public void ToggleRecording(){if(isRecording||isWaitingForYaw||_isWaitingForEnter)CancelCapture();else StartCapture();}

    // ========================================================================
    //                  UI SETUP
    // ========================================================================

    private void SetupUI()
    {
        if(calibrateButton!=null)calibrateButton.onClick.AddListener(Calibrate);
        if(calibrateButton2!=null)calibrateButton2.onClick.AddListener(Calibrate);
        if(calibrateYawButton!=null)calibrateYawButton.onClick.AddListener(CalibrateYaw);
        if(connectButton!=null)connectButton.onClick.AddListener(ToggleConnection);
        if(resetButton!=null)resetButton.onClick.AddListener(ResetCalibration);
        if(recordButton!=null)recordButton.onClick.AddListener(ToggleRecording);
        if(clearButton!=null)clearButton.onClick.AddListener(ClearSelectedYawFolder);
        if(clearAllButton!=null)clearAllButton.onClick.AddListener(ClearAllFootage);
        if(cancelButton!=null){cancelButton.onClick.AddListener(CancelCapture);cancelButton.interactable=true;}
        if(yawBackButton!=null)yawBackButton.onClick.AddListener(YawBack);
        if(yawFrontButton!=null)yawFrontButton.onClick.AddListener(YawFront);
        if(directionBackButton!=null)directionBackButton.onClick.AddListener(DirectionBack);
        if(directionFrontButton!=null)directionFrontButton.onClick.AddListener(DirectionFront);
        if(clearDirectionButton!=null)clearDirectionButton.onClick.AddListener(ClearSelectedDirectionFootage);
        if(browseSaveLocationButton!=null)browseSaveLocationButton.onClick.AddListener(BrowseSaveLocation);
        if(openSaveDirectoryButton!=null)openSaveDirectoryButton.onClick.AddListener(OpenSaveDirectory);
        if(setupSaveLocationButton!=null)setupSaveLocationButton.onClick.AddListener(SetupSaveLocation);
        if(calibratePressureButton!=null)calibratePressureButton.onClick.AddListener(SendForceCalibrate);
        if(resetPressureButton!=null)resetPressureButton.onClick.AddListener(SendForceReset);
        if(clampPitchRollToggle!=null){clampPitchRollToggle.isOn=clampPitchRoll;clampPitchRollToggle.onValueChanged.AddListener(val=>clampPitchRoll=val);}
        if(yawLockToggle!=null){yawLockToggle.isOn=enableYawLock;yawLockToggle.onValueChanged.AddListener(val=>enableYawLock=val);}
        if(masterFilterToggle!=null){masterFilterToggle.isOn=enableFilters;masterFilterToggle.onValueChanged.AddListener(val=>enableFilters=val);}
        if(continuousCaptureToggle!=null){continuousCaptureToggle.isOn=continuousCapture;continuousCaptureToggle.onValueChanged.AddListener(val=>continuousCapture=val);}
        if(enable360CaptureToggle!=null){enable360CaptureToggle.isOn=enable360Capture;enable360CaptureToggle.onValueChanged.AddListener(On360ToggleChanged);}
    }

    private void On360ToggleChanged(bool val)
    {
        enable360Capture=val;if(!val)ResetExtendedSliders();InitializeAllSliders();SetupYawDropdown();
        if(currentSliderIndex>=_yawAngles.Length){currentSliderIndex=_yawAngles.Length-1;currentCaptureYaw=_yawAngles[currentSliderIndex];UpdateCompassLabels();}
        LoadSliderCountsFromDisk();RefreshAllSlidersFromDisk();CheckFolderExists();
    }

    private void ResetExtendedSliders()
    {
        for(int yaw=190;yaw<=350;yaw+=10){Slider fwd=GetForwardSlider(yaw);Slider bwd=GetBackwardSlider(yaw);Slider left=GetLeftSlider(yaw);Slider right=GetRightSlider(yaw);if(fwd!=null)fwd.value=0;if(bwd!=null)bwd.value=0;if(left!=null)left.value=0;if(right!=null)right.value=0;}
    }

    public void OpenSaveDirectory()
    {
        string f=string.IsNullOrEmpty(saveLocation)?Path.Combine(Application.persistentDataPath,rootFolderName):Path.Combine(saveLocation,rootFolderName);
        if(!Directory.Exists(f))Directory.CreateDirectory(f);Application.OpenURL("file://"+f);captureStatus="Opened: "+f;
    }

    public void BrowseSaveLocation()
    {
#if UNITY_EDITOR
        string path=EditorUtility.OpenFolderPanel("Select Save Location",saveLocation,"");
        if(!string.IsNullOrEmpty(path)){saveLocation=path;SaveSaveLocation();captureStatus="Save location updated";if(saveLocationText!=null)saveLocationText.text="Save "+saveLocation;}
#elif UNITY_STANDALONE_WIN
        string path=WindowsFolderBrowser.OpenFolderPanel("Select Save Location",saveLocation);
        if(!string.IsNullOrEmpty(path)){saveLocation=path;SaveSaveLocation();captureStatus="Save location updated";if(saveLocationText!=null)saveLocationText.text="Save "+saveLocation;}
#else
        string f=string.IsNullOrEmpty(saveLocation)?Application.persistentDataPath:saveLocation;
        if(!Directory.Exists(f))Directory.CreateDirectory(f);Application.OpenURL("file://"+f);captureStatus="Opened folder "+f;
#endif
    }

    public void SetupSaveLocation()
    {
        BrowseSaveLocation();
        if(!string.IsNullOrEmpty(saveLocation)){PlayerPrefs.SetInt("BHI360_SaveSetupDone",1);PlayerPrefs.Save();captureStatus="SAVE LOCATION SET";if(loginController!=null)loginController.OnSaveSetupComplete();}
    }

#if UNITY_STANDALONE_WIN && !UNITY_EDITOR
    public static class WindowsFolderBrowser
    {
        [DllImport("shell32.dll")] private static extern int SHILCreateFromPath([MarshalAs(UnmanagedType.LPWStr)]string pszPath,out IntPtr ppIdl,ref uint rgflnOut);
        [DllImport("shell32.dll")] private static extern int SHCreateItemFromIDList(IntPtr pidl,ref Guid riid,out IShellItem ppv);
        [DllImport("ole32.dll")]   private static extern void CoTaskMemFree(IntPtr pv);
        [ComImport][Guid("DC1C5A9C-E88A-4dde-A5A1-60F82A20AEF7")] private class FileOpenDialogClass{}
        [ComImport][Guid("42f85136-db7e-439c-85f1-e4075d135fc8")][InterfaceType(ComInterfaceType.InterfaceIsIUnknown)]
        private interface IFileOpenDialog{[PreserveSig]int Show(IntPtr h);void SetFileTypes();void SetFileTypeIndex();void GetFileTypeIndex();void Advise();void Unadvise();void SetOptions(FOS f);void GetOptions();void SetDefaultFolder(IShellItem p);void SetFolder(IShellItem p);void GetFolder();void GetCurrentSelection();void SetFileName([MarshalAs(UnmanagedType.LPWStr)]string n);void GetFileName();void SetTitle([MarshalAs(UnmanagedType.LPWStr)]string t);void SetOkButtonLabel();void SetFileNameLabel();void GetResult(out IShellItem p);}
        [ComImport][Guid("43826D1E-E718-42EE-BC55-A1E261C37BFE")][InterfaceType(ComInterfaceType.InterfaceIsIUnknown)]
        private interface IShellItem{void BindToHandler();void GetParent();void GetDisplayName(SIGDN s,[MarshalAs(UnmanagedType.LPWStr)]out string n);void GetAttributes();void Compare();}
        [Flags] private enum FOS:uint{FOS_PICKFOLDERS=0x20,FOS_FORCEFILESYSTEM=0x40,FOS_NOCHANGEDIR=0x08}
        private enum SIGDN:uint{SIGDN_FILESYSPATH=0x80058000}
        public static string OpenFolderPanel(string title,string startPath)
        {
            try{IFileOpenDialog d=(IFileOpenDialog)new FileOpenDialogClass();d.SetOptions(FOS.FOS_PICKFOLDERS|FOS.FOS_FORCEFILESYSTEM|FOS.FOS_NOCHANGEDIR);d.SetTitle(title);
            if(!string.IsNullOrEmpty(startPath)&&Directory.Exists(startPath)){uint r=0;if(SHILCreateFromPath(startPath,out IntPtr pidl,ref r)==0){Guid g=typeof(IShellItem).GUID;if(SHCreateItemFromIDList(pidl,ref g,out IShellItem folder)==0)d.SetFolder(folder);CoTaskMemFree(pidl);}}
            if(d.Show(IntPtr.Zero)==0){d.GetResult(out IShellItem item);item.GetDisplayName(SIGDN.SIGDN_FILESYSPATH,out string path);return path;}}catch{}return null;
        }
    }
#endif

    // ========================================================================
    //                  UI UPDATE
    // ========================================================================

    private void UpdateUI()
    {
        if(yawText!=null)yawText.text="ROTATE: "+DisplayYaw.ToString("F1");
        if(pitchText!=null)pitchText.text="TILT: "+Pitch.ToString("F1");
        if(rollText!=null)rollText.text="ROCK: "+Roll.ToString("F1");
        if(selectedYawText!=null){bool inRange=IsYawInTolerance();selectedYawText.text="TARGET: "+DisplayCaptureYaw+" | NOW: "+DisplayYaw.ToString("F0")+" | "+(inRange?"OK":"ROTATE");}
        if(waitingForYawText!=null)
        {
            if(isWaitingForYaw){float diff=Mathf.Abs(Yaw-currentCaptureYaw);if(diff>180f)diff=360f-diff;bool isMatch=diff<=startYawTolerance;waitingForYawText.text=">>> ROTATE TO EXACTLY "+DisplayCaptureYaw+" ("+(isMatch?"MATCH!":"Off: "+diff.ToString("F1"))+")";waitingForYawText.gameObject.SetActive(true);}
            else if(_isWaitingForEnter){waitingForYawText.text=">>> YAW "+DisplayCaptureYaw+" MATCHED - Press ENTER to capture <<<";waitingForYawText.gameObject.SetActive(true);}
            else waitingForYawText.gameObject.SetActive(false);
        }
        if(overallProgressText!=null)overallProgressText.text=overallProgress;
        if(connectionStatusText!=null)connectionStatusText.text=IsConnected?"CONNECTED":"DISCONNECTED";
        if(firmwareStatusText!=null)firmwareStatusText.text=FirmwareStatus;
        if(recordingStatusText!=null)recordingStatusText.text=captureStatus;
        if(frameTrackingText!=null)frameTrackingText.text=frameTrackingDisplay;
        if(missingFramesText!=null)missingFramesText.text=missingFramesDisplay;
        if(saveLocationText!=null)saveLocationText.text=string.IsNullOrEmpty(saveLocation)?"Save: Default":"Save: "+saveLocation;

        // Force display — "--" until first packet, then live value + ADC diagnostic
        if(forceText!=null)
            forceText.text = ForceDataReceived
                ? string.Format("FORCE: {0:F1}N  ADC:{1}  ST:{2}{3}", ForceNewtons, ForceAdcRaw, ForceState, PressureCalibrated ? "" : "  (UNCAL)")
                : "FORCE: --";
    }

    // ========================================================================
    //                  CONNECTION
    // ========================================================================

    public void Connect()
    {
        if(_disposed||IsConnected)return;
        if(autoFindPort){FirmwareStatus="Scanning ports...";Thread t=new Thread(AutoFindAndConnect){IsBackground=true};t.Start();}
        else ConnectToPort(portName);
    }

    private void ConnectToPort(string port)
    {
        if(_disposed||IsConnected)return;
        FirmwareStatus="Connecting to "+port+"...";
        try
        {
            _serialPort=new SerialPort(port,baudRate){ReadTimeout=readTimeout,WriteTimeout=readTimeout,DtrEnable=true,RtsEnable=true};
            _serialPort.Open();
            _isRunning=true;_lastPacketTime=float.MaxValue;portName=port;
            _readThread=new Thread(ReadThread){IsBackground=true};_readThread.Start();
        }
        catch(Exception e){FirmwareStatus="Failed ("+port+"): "+e.Message;}
    }

    private void AutoFindAndConnect()
    {
        string[]ports=SerialPort.GetPortNames();
        if(ports.Length==0){FirmwareStatus="No COM ports found";return;}
        FirmwareStatus="Scanning "+ports.Length+" ports...";
        foreach(string port in ports)
        {
            if(_disposed||IsConnected)return;
            FirmwareStatus="Trying "+port+"...";
            SerialPort testPort=null;
            try
            {
                testPort=new SerialPort(port,baudRate){ReadTimeout=(int)(autoScanTimeout*1000),WriteTimeout=500,DtrEnable=true,RtsEnable=true,NewLine="\n"};
                testPort.Open();
                var sw=System.Diagnostics.Stopwatch.StartNew();bool found=false;
                while(sw.Elapsed.TotalSeconds<autoScanTimeout&&!_disposed)
                {
                    try{string line=testPort.ReadLine();if(!string.IsNullOrEmpty(line)&&(line.Trim().StartsWith("<QUAT,")||line.Contains("UART")||line.Contains("READY")||line.Contains("Ready")||line.Contains("Stream")||line.Contains("FSR")||line.Contains("\"f\":")))  {found=true;break;}}
                    catch(TimeoutException){break;}catch{break;}
                }
                testPort.Close();testPort.Dispose();testPort=null;
                if(found){FirmwareStatus="Found sensor on "+port;Thread.Sleep(200);ConnectToPort(port);return;}
            }
            catch{if(testPort!=null){try{testPort.Close();testPort.Dispose();}catch{}}}
        }
        FirmwareStatus="Sensor not found on any port";
    }

    public void Disconnect()
    {
        _isRunning=false;IsConnected=false;
        if(_readThread!=null){_readThread.Join(500);_readThread=null;}
        if(_serialPort!=null){try{if(_serialPort.IsOpen)_serialPort.Close();_serialPort.Dispose();}catch{}_serialPort=null;}
        FirmwareStatus="Disconnected";FirmwareReady=false;OnDisconnected?.Invoke();
    }

    public void ToggleConnection(){if(IsConnected)Disconnect();else Connect();}

    private void CheckConnection()
    {
        IsReceivingData=(Time.time-_lastPacketTime)<0.5f;
        if(IsConnected&&(Time.time-_lastPacketTime)>2f)
        {
            IsConnected=false;FirmwareStatus="Connection Lost";
            if(autoReconnect){_reconnectTimer-=Time.deltaTime;if(_reconnectTimer<=0f){_reconnectTimer=2f;Disconnect();Connect();}}
        }
    }

    private void UpdateStatistics()
    {
        _ppsTimer+=Time.deltaTime;
        if(_ppsTimer>=1f){PacketsPerSecond=TotalPackets-_lastPacketCount;_lastPacketCount=TotalPackets;_ppsTimer=0f;}
    }

    // ========================================================================
    //   READ THREAD — CHARACTER BUFFER PARSER (v11.3 FIX)
    //
    //   REPLACES ReadLine() which caused OS serial buffer to concatenate
    //   multiple QUAT packets into one line, breaking StartsWith/EndsWith checks.
    //
    //   NEW APPROACH: read one byte at a time into a local StringBuilder.
    //   Extract complete packets by their natural delimiters:
    //     QUAT packet : starts with '<', ends with '>'
    //     JSON packet : starts with '{', ends with '}'
    //   Any garbage between packets is silently discarded.
    //   This is robust regardless of how the OS chunks the serial bytes.
    // ========================================================================

    private void ReadThread()
    {
        StringBuilder sb   = new StringBuilder(256);
        bool inQuat        = false;   // currently inside < ... >
        bool inJson        = false;   // currently inside { ... }
        byte[] oneByte     = new byte[1];

        while (_isRunning && !_disposed)
        {
            try
            {
                if (_serialPort == null || !_serialPort.IsOpen) { Thread.Sleep(10); continue; }

                int bytesRead = _serialPort.Read(oneByte, 0, 1);
                if (bytesRead <= 0) continue;

                char c = (char)oneByte[0];

                // ── Start of QUAT packet ──
                if (c == '<')
                {
                    sb.Clear();
                    sb.Append(c);
                    inQuat = true;
                    inJson = false;
                    continue;
                }

                // ── Start of JSON packet ──
                if (c == '{')
                {
                    sb.Clear();
                    sb.Append(c);
                    inJson = true;
                    inQuat = false;
                    continue;
                }

                // ── End of QUAT packet ──
                if (c == '>' && inQuat)
                {
                    sb.Append(c);
                    string packet = sb.ToString();
                    sb.Clear();
                    inQuat = false;
                    if (packet.StartsWith("<QUAT,"))
                        ParsePacket(packet);
                    continue;
                }

                // ── End of JSON packet ──
                if (c == '}' && inJson)
                {
                    sb.Append(c);
                    string packet = sb.ToString();
                    sb.Clear();
                    inJson = false;
                    if (packet.Contains("\"f\":"))
                        ParseForceLine(packet);
                    continue;
                }

                // ── Accumulate inside a packet ──
                if (inQuat || inJson)
                {
                    sb.Append(c);

                    // Guard against runaway buffer (corrupt stream)
                    if (sb.Length > 512)
                    {
                        sb.Clear();
                        inQuat = false;
                        inJson = false;
                    }
                }
                // Characters outside any packet are silently discarded
            }
            catch (TimeoutException) { }
            catch (Exception)
            {
                // Serial port closed or disconnected
                Thread.Sleep(10);
            }
        }
    }

    // ========================================================================
    //                  PACKET PARSERS
    // ========================================================================

    private void ParsePacket(string pkt)
    {
        try
        {
            // pkt = "<QUAT,w,x,y,z,ax,ay,az,gx,gy,gz>"
            string data = pkt.Substring(6, pkt.Length - 7);
            string[] v = data.Split(',');
            if (v.Length < 4) return;

            float w = float.Parse(v[0], CultureInfo.InvariantCulture);
            float x = float.Parse(v[1], CultureInfo.InvariantCulture);
            float y = float.Parse(v[2], CultureInfo.InvariantCulture);
            float z = float.Parse(v[3], CultureInfo.InvariantCulture);

            float magSq = w*w + x*x + y*y + z*z;
            if (magSq < 0.9f || magSq > 1.1f) return;
            float mag = Mathf.Sqrt(magSq); w/=mag; x/=mag; y/=mag; z/=mag;

            float ax=0,ay=0,az=0,gx=0,gy=0,gz=0;
            if (v.Length >= 7) { ax=float.Parse(v[4],CultureInfo.InvariantCulture); ay=float.Parse(v[5],CultureInfo.InvariantCulture); az=float.Parse(v[6],CultureInfo.InvariantCulture); }
            if (v.Length >= 10){ gx=float.Parse(v[7],CultureInfo.InvariantCulture); gy=float.Parse(v[8],CultureInfo.InvariantCulture); gz=float.Parse(v[9],CultureInfo.InvariantCulture); }

            lock (_dataLock) { _tQw=w;_tQx=x;_tQy=y;_tQz=z;_tAx=ax;_tAy=ay;_tAz=az;_tGx=gx;_tGy=gy;_tGz=gz;_newData=true; }

            TotalPackets++;
            _lastPacketTime = Time.time;
            if (!IsConnected) { IsConnected=true; FirmwareStatus="Streaming"; FirmwareReady=true; OnConnected?.Invoke(); }
        }
        catch { }
    }

    /// <summary>
    /// Parse FSR force JSON: {"f":X.XX,"raw":X.XX,"cal":0,"adc":NNNN}
    /// Runs on read thread — writes to staging variables only.
    /// </summary>
    private void ParseForceLine(string line)
    {
        try
        {
            float? f   = ExtractJsonFloat(line, "\"f\":");
            float? raw = ExtractJsonFloat(line, "\"raw\":");
            int?   cal = ExtractJsonInt(line,   "\"cal\":");
            int?   adc = ExtractJsonInt(line,   "\"adc\":");
            int?   st  = ExtractJsonInt(line,   "\"st\":");

            if (!f.HasValue) return; // require at least "f" field

            lock (_dataLock)
            {
                _tForce            = f.Value;
                _tForceRaw         = raw ?? f.Value;
                _tPressureCalibrated = cal.HasValue && cal.Value == 1;
                _tForceAdcRaw      = adc.HasValue ? (uint)Mathf.Max(0, adc.Value) : 0u;
                _tForceState       = st ?? 0;
                _newForceData      = true;
            }
        }
        catch { }
    }

    private static float? ExtractJsonFloat(string json, string key)
    {
        int idx = json.IndexOf(key, StringComparison.Ordinal); if (idx < 0) return null;
        idx += key.Length; while (idx < json.Length && json[idx] == ' ') idx++;
        int end = idx; while (end < json.Length && (char.IsDigit(json[end]) || json[end] == '.' || json[end] == '-')) end++;
        if (end == idx) return null;
        if (float.TryParse(json.Substring(idx, end-idx), NumberStyles.Float, CultureInfo.InvariantCulture, out float r)) return r;
        return null;
    }

    private static int? ExtractJsonInt(string json, string key)
    {
        int idx = json.IndexOf(key, StringComparison.Ordinal); if (idx < 0) return null;
        idx += key.Length; while (idx < json.Length && json[idx] == ' ') idx++;
        int end = idx; while (end < json.Length && (char.IsDigit(json[end]) || json[end] == '-')) end++;
        if (end == idx) return null;
        if (int.TryParse(json.Substring(idx, end-idx), out int r)) return r;
        return null;
    }

    // ========================================================================
    //                  DISPOSE
    // ========================================================================

    public void Dispose()
    {
        if (_disposed) return; _disposed = true;
        if (isRecording || isWaitingForYaw) CancelCapture();
        StopCaptureCard(); Disconnect(); GC.SuppressFinalize(this);
    }

    ~BHI360UltrasoundProbe() => Dispose();

    // ========================================================================
    //                  PUBLIC HELPERS
    // ========================================================================

    public Vector3 GetAngles() => new Vector3(Yaw, Pitch, Roll);
    public bool IsReady() => IsConnected && FirmwareReady && IsCalibrated;
    public bool IsCaptureReady() => _camTex != null && _camTex.isPlaying;
    public static string[] GetAvailablePorts() => SerialPort.GetPortNames();
}
