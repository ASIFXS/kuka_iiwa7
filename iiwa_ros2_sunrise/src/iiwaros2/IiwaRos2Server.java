package iiwaros2;

import static com.kuka.roboticsAPI.motionModel.BasicMotions.circ;
import static com.kuka.roboticsAPI.motionModel.BasicMotions.lin;
import static com.kuka.roboticsAPI.motionModel.BasicMotions.linRel;
import static com.kuka.roboticsAPI.motionModel.BasicMotions.ptp;
import static com.kuka.roboticsAPI.motionModel.HRCMotions.handGuiding;

import java.io.BufferedInputStream;
import java.io.IOException;
import java.io.InputStream;
import java.io.OutputStream;
import java.io.PrintWriter;
import java.io.Serializable;
import java.net.ServerSocket;
import java.net.Socket;
import java.net.SocketTimeoutException;
import java.security.MessageDigest;
import java.util.ArrayList;
import java.util.HashMap;
import java.util.List;
import java.util.Locale;
import java.util.Map;
import java.util.concurrent.TimeUnit;

import com.kuka.common.ThreadUtil;
import com.kuka.connectivity.motionModel.smartServo.ISmartServoRuntime;
import com.kuka.connectivity.motionModel.smartServo.SmartServo;
import com.kuka.connectivity.motionModel.smartServoLIN.ISmartServoLINRuntime;
import com.kuka.connectivity.motionModel.smartServoLIN.SmartServoLIN;
import com.kuka.roboticsAPI.applicationModel.RoboticsAPIApplication;
import com.kuka.roboticsAPI.conditionModel.ForceCondition;
import com.kuka.roboticsAPI.conditionModel.ICondition;
import com.kuka.roboticsAPI.deviceModel.Device;
import com.kuka.roboticsAPI.deviceModel.JointPosition;
import com.kuka.roboticsAPI.deviceModel.LBR;
import com.kuka.roboticsAPI.geometricModel.Frame;
import com.kuka.roboticsAPI.geometricModel.LoadData;
import com.kuka.roboticsAPI.geometricModel.ObjectFrame;
import com.kuka.roboticsAPI.geometricModel.Tool;
import com.kuka.roboticsAPI.geometricModel.math.CoordinateAxis;
import com.kuka.roboticsAPI.geometricModel.math.Transformation;
import com.kuka.roboticsAPI.geometricModel.physics.Inertia;
import com.kuka.roboticsAPI.motionModel.CIRC;
import com.kuka.roboticsAPI.motionModel.CartesianPTP;
import com.kuka.roboticsAPI.motionModel.LIN;
import com.kuka.roboticsAPI.motionModel.PTP;
import com.kuka.roboticsAPI.motionModel.RelativeLIN;
import com.kuka.roboticsAPI.motionModel.ErrorHandlingAction;
import com.kuka.roboticsAPI.motionModel.IErrorHandler;
import com.kuka.roboticsAPI.motionModel.IMotionContainer;
import com.kuka.roboticsAPI.motionModel.MotionBatch;
import com.kuka.roboticsAPI.motionModel.PositionHold;
import com.kuka.roboticsAPI.motionModel.controlModeModel.CartesianImpedanceControlMode;
import com.kuka.roboticsAPI.motionModel.controlModeModel.IMotionControlMode;
import com.kuka.roboticsAPI.motionModel.controlModeModel.JointImpedanceControlMode;
import com.kuka.roboticsAPI.motionModel.controlModeModel.PositionControlMode;
import com.kuka.roboticsAPI.geometricModel.CartDOF;
import com.kuka.roboticsAPI.persistenceModel.processDataModel.IProcessData;
import com.kuka.roboticsAPI.sensorModel.ForceSensorData;
import com.kuka.roboticsAPI.sensorModel.TorqueSensorData;
import com.kuka.roboticsAPI.uiModel.userKeys.IUserKey;
import com.kuka.roboticsAPI.uiModel.userKeys.IUserKeyBar;
import com.kuka.roboticsAPI.uiModel.userKeys.IUserKeyListener;
import com.kuka.roboticsAPI.uiModel.userKeys.UserKeyAlignment;
import com.kuka.roboticsAPI.uiModel.userKeys.UserKeyEvent;
import com.kuka.roboticsAPI.uiModel.userKeys.UserKeyLED;
import com.kuka.roboticsAPI.uiModel.userKeys.UserKeyLEDSize;

/**
 * iiwa_ros2 robot-side server for the KUKA LBR iiwa 7 R800 (Sunrise.OS 1.16).
 * <p>
 * Plain-text TCP protocol, one command per line, used by the ROS 2 Jazzy
 * package "iiwa_ros2_driver" (but any TCP client works, e.g. netcat/Python).
 * <ul>
 * <li>Port 30001: command channel. Client sends one line, robot answers one
 * line starting with "OK" or "ERR".</li>
 * <li>Port 30002: state channel. Robot streams one "S ..." line per cycle
 * (default 100 Hz).</li>
 * </ul>
 * Units on the wire: joints in rad, positions in mm, angles in rad (KUKA A,B,C
 * = rotation about Z,Y,X), forces in N, torques in Nm, mass in kg.
 * <p>
 * Ports 30000-30010 are the ports Sunrise opens for user applications on
 * the KLI interface; do not change to other ports.
 * <p>
 * Settings live in process data "r2_*" (RoboticsAPI.data.xml). They can be
 * edited on the SmartPad (Process data view) and from ROS 2 (SET / GET /
 * LIST); both directions are synchronised while the app runs. Two user key
 * bars ("ROS2", "ROS2 force") give freedrive, stop, override, force stop and
 * a ROS lock on the SmartPad.
 * <p>
 * This application does NOT change any safety function: safety configuration,
 * CRR/KRF mode, enabling switch, E-stop and collision monitoring stay as they are.
 * <p>
 * See README.md in the iiwa_ros2_ws folder for the complete command list.
 */
public class IiwaRos2Server extends RoboticsAPIApplication {

	private static final String VERSION = "iiwa_ros2 1.1";
	private int cmdPort = 30001;    // process data r2_cmd_port (applies at app start)
	private int statePort = 30002;  // process data r2_state_port (applies at app start)

	// ------------------------------------------------------------------
	// robot
	// ------------------------------------------------------------------
	private LBR lbr;
	private Tool tool;
	private ObjectFrame tcp;
	private JointPosition minJoint;
	private JointPosition maxJoint;

	private final Object lock = new Object();
	private volatile boolean running = true;

	// ------------------------------------------------------------------
	// settings (changed through commands)
	// ------------------------------------------------------------------
	private double jointVelRel = 0.2;   // 0..1 of max joint speed
	private double jointAccRel = 0.2;   // 0..1 of max joint acceleration
	private double cartVel = 100.0;     // mm/s for LIN motions
	private double cartAcc = 200.0;     // mm/s^2 for LIN motions
	private double cartOriVel = 0.5;    // rad/s for Cartesian servo (twist)
	private IMotionControlMode controlMode = new PositionControlMode();
	private String controlModeName = "position";

	// ------------------------------------------------------------------
	// force control (Cartesian impedance only)
	// ------------------------------------------------------------------
	/**
	 * Hard ceilings (cannot be raised from the network). Edit here only if you know what you do.
	 * Torque: wrist joints A6/A7 of the iiwa 7 R800 are rated 40 Nm.
	 * Force: the arm cannot produce much more than this in useful poses anyway.
	 */
	private static final double HARD_MAX_ADD_FORCE = 300.0;
	private static final double HARD_MAX_ADD_TORQUE = 40.0;
	/** Highest accepted force-stop threshold, N (already above what the arm can push). */
	private static final double HARD_MAX_FORCE_STOP = 500.0;

	/** Adjustable caps (SET_FORCE_CAPS, ROS params max_extra_force / max_extra_torque). */
	private double addForceCap = 150.0;
	private double addTorqueCap = 40.0;

	private double[] cartStiff = new double[] { 2000, 2000, 2000, 200 }; // x y z (N/m), rot (Nm/rad)
	private double cartDamp = 0.7;
	private double[] addWrench = new double[] { 0, 0, 0, 0, 0, 0 };       // fx fy fz (N) tx ty tz (Nm), TCP frame
	private double maxCtrlForce = 0.0;                                     // N, 0 = KUKA default (off)
	private boolean maxCtrlForceStop = false;
	private double[] maxPathDev = new double[] { 0, 0, 0 };                // mm, 0 = KUKA default (off)

	// force stop condition for MOVE_* motions
	private double forceStopThreshold = 40.0;                              // N, 0 = off
	private String forceStopAxis = "all";                                  // all | x | y | z (TCP frame)
	private boolean motionHasForceStop = false;

	// payload (kg, mm, kg*m^2) and TCP offset (mm, rad)
	private double payloadMass = 0.0;
	private double[] payloadCog = new double[] { 0, 0, 0 };
	private double[] payloadInertia = new double[] { 0, 0, 0 };
	private double[] tcpOffset = new double[] { 0, 0, 0, 0, 0, 0 };

	// ------------------------------------------------------------------
	// motion state
	// ------------------------------------------------------------------
	private IMotionContainer motion = null;           // PTP/LIN/freedrive
	private ISmartServoRuntime servo = null;          // joint streaming
	private ISmartServoLINRuntime servoLin = null;    // Cartesian streaming
	private Frame servoLinTarget = null;
	private volatile String mode = "idle";           // idle|motion|servo_joint|servo_cart|freedrive|hold
	private volatile String lastError = "none";
	private volatile int stateRateHz = 100;

	private ServerSocket cmdServer = null;
	private ServerSocket stateServer = null;
	private volatile String commandClient = "none";
	private volatile int clientCount = 0;
	private int clientCounter = 0;

	/** One TCP command connection (ROS driver, web pendant, netcat, ...). */
	private static class ClientCtx {
		final int id;
		final String addr;
		volatile boolean dev = false;   // developer mode unlocked on this connection

		ClientCtx(int id, String addr) {
			this.id = id;
			this.addr = addr;
		}
	}

	/** Robustness limits for the network side (KLI). */
	private static final int MAX_CMD_CLIENTS = 8;
	private static final int MAX_STATE_CLIENTS = 8;
	private static final int MAX_LINE = 4096;
	private volatile int stateClients = 0;
	/** Wrong developer passwords: after 5 in a row, all logins are refused for 60 s. */
	private int devFailures = 0;
	private long devLockedUntil = 0;

	/** Connection that started the current streaming / program (stopped if it disconnects). */
	private int servoOwner = -1;

	// ------------------------------------------------------------------
	// developer mode
	// ------------------------------------------------------------------
	/** SHA-256 of the developer password (the password itself is not stored in the code). */
	private static final String DEV_PASSWORD_SHA256 = "5ea9bba65a6051512021a669366acdf85b79253bec97948d47757ba4fa589b33";
	/** SmartPad developer mode (password typed into process data "ROS2 dev: Password"). */
	private volatile long pendantDevUntil = 0;
	private static final long PENDANT_DEV_MS = 15L * 60L * 1000L;

	// ------------------------------------------------------------------
	// program mode (teach-in programs for students)
	// ------------------------------------------------------------------
	/** One program step. type: PTP_J, PTP_C, LIN, LIN_REL, CIRC, WAIT. */
	private static class Step {
		String type;
		double speed;   // 0.01..1 fraction of the configured speed (joint_vel_rel / cart_vel)
		double blend;   // mm, 0 = exact stop
		double[] v;
	}

	private final List<Step> program = new ArrayList<Step>();
	private volatile boolean progRunning = false;
	private volatile int progGen = 0;
	private volatile int progStep = -1;
	private volatile int progLoop = 0;
	private volatile int progLoops = 1;
	private volatile int progSteps = 0;
	private volatile String progResult = "none";
	private IMotionContainer progPrev = null;
	private IMotionContainer progLast = null;

	// ------------------------------------------------------------------
	// freedrive / servo tuning (also SmartPad + ROS settings)
	// ------------------------------------------------------------------
	private String freedriveType = "impedance";   // impedance | handguiding
	private double freedriveStiffness = 0.0;      // Nm/rad
	private double freedriveDamping = 0.7;        // 0.1..1
	private double servoMinTime = 0.02;           // s, SmartServo minimum trajectory execution time
	private double twistMaxLead = 20.0;           // mm, max lead of the twist target over the real robot

	// ------------------------------------------------------------------
	// SmartPad: settings sync, user keys, ROS lock
	// ------------------------------------------------------------------
	/**
	 * Every setting that is editable on the SmartPad (process data "r2_" + key)
	 * and from ROS (SET key value). Units: mm, deg for tcp_a/b/c, N, Nm, s, Hz.
	 */
	private static final String[] SETTING_KEYS = new String[] { "joint_vel_rel", "joint_acc_rel", "cart_vel",
			"cart_acc", "cart_ori_vel", "override", "payload_mass", "payload_cog_x", "payload_cog_y", "payload_cog_z",
			"payload_jx", "payload_jy", "payload_jz", "tcp_x", "tcp_y", "tcp_z", "tcp_a", "tcp_b", "tcp_c",
			"force_stop", "force_stop_axis", "force_cap", "torque_cap", "freedrive_type", "freedrive_stiffness",
			"freedrive_damping", "servo_min_time", "twist_max_lead", "state_rate", "cmd_port", "state_port" };

	private final Map<String, Object> pdLast = new HashMap<String, Object>();
	private boolean loadingSettings = false;
	/** true = ROS may only read state / stop; set with the ROS LOCK key on the SmartPad. */
	private volatile boolean rosLocked = false;
	private double savedForceStop = 40.0;
	private IUserKey keyFreedrive, keyStop, keyOverride, keyForceStop, keyLock, keyPosMode, keyInfo, keyDev, keyProg;
	private String keySignature = "";
	private String lastStatus = "";

	// ==================================================================
	// life cycle
	// ==================================================================

	@Override
	public void initialize() {
		lbr = getContext().getDeviceFromType(LBR.class);
		minJoint = lbr.getJointLimits().getMinJointPosition();
		maxJoint = lbr.getJointLimits().getMaxJointPosition();
		loadSettingsFromPendant();   // r2_* process data -> fields
		rebuildTool();

		// keep the application alive if an asynchronous motion fails
		// (e.g. collision / limit). The error is reported in the state line.
		getApplicationControl().registerMoveAsyncErrorHandler(new IErrorHandler() {
			@Override
			public ErrorHandlingAction handleError(Device device, IMotionContainer failedContainer,
					List<IMotionContainer> canceledContainers) {
				lastError = "motion_failed";
				getLogger().warn("iiwa_ros2: asynchronous motion failed: " + failedContainer.getErrorMessage());
				synchronized (lock) {
					servo = null;
					servoLin = null;
					motion = null;
					if (progRunning) {
						progRunning = false;
						progResult = "motion_failed";
					}
					mode = "idle";
				}
				return ErrorHandlingAction.Ignore;
			}
		});
	}

	@Override
	public void run() {
		getLogger().info(VERSION + ": command port " + cmdPort + ", state port " + statePort);
		createUserKeys();

		Thread stateThread = new Thread(new Runnable() {
			public void run() {
				stateLoop();
			}
		}, "iiwa_ros2_state");
		stateThread.setDaemon(true);
		stateThread.start();

		Thread cmdThread = new Thread(new Runnable() {
			public void run() {
				commandLoop();
			}
		}, "iiwa_ros2_cmd");
		cmdThread.setDaemon(true);
		cmdThread.start();

		// supervise: mark finished motions as idle, sync SmartPad settings, update keys
		long lastSync = 0;
		while (running) {
			long now = System.currentTimeMillis();
			if (now - lastSync > 300) {
				lastSync = now;
				syncPendant();
				updateKeysAndStatus();
			}
			synchronized (lock) {
				if (motion != null && motion.isFinished()) {
					if (motionHasForceStop) {
						try {
							if (motion.getFiredBreakConditionInfo() != null) {
								lastError = "force_stop";
								getLogger().info("iiwa_ros2: motion stopped by force condition");
							}
						} catch (Exception e) {
							// no break info available
						}
					}
					motion = null;
					motionHasForceStop = false;
					if ("motion".equals(mode) || "freedrive".equals(mode) || "hold".equals(mode))
						mode = "idle";
				}
			}
			ThreadUtil.milliSleep(20);
		}
	}

	@Override
	public void dispose() {
		running = false;
		closeQuietly(cmdServer);
		closeQuietly(stateServer);
		try {
			stopAll();
		} catch (Exception e) {
			// ignore on shutdown
		}
		super.dispose();
	}

	// ==================================================================
	// networking
	// ==================================================================

	private void commandLoop() {
		try {
			cmdServer = new ServerSocket(cmdPort);
			cmdServer.setSoTimeout(1000);
		} catch (IOException e) {
			getLogger().error("iiwa_ros2: cannot open command port " + cmdPort + ": " + e);
			running = false;
			return;
		}
		// several clients at once (e.g. ROS driver + web pendant), one thread each
		while (running) {
			Socket client = null;
			try {
				client = cmdServer.accept();
			} catch (SocketTimeoutException e) {
				continue;
			} catch (IOException e) {
				if (running)
					getLogger().warn("iiwa_ros2: accept failed: " + e);
				continue;
			}
			final Socket c = client;
			final ClientCtx ctx;
			synchronized (lock) {
				ctx = new ClientCtx(++clientCounter, String.valueOf(client.getInetAddress()).replace("/", ""));
			}
			Thread th = new Thread(new Runnable() {
				public void run() {
					serveClient(c, ctx);
				}
			}, "iiwa_ros2_client_" + ctx.id);
			th.setDaemon(true);
			th.start();
		}
	}

	/** Reads one line (ASCII, '\n' terminated, '\r' ignored); null at end of stream; max MAX_LINE chars. */
	private static String readLineLimited(InputStream in, StringBuilder buf) throws IOException {
		while (true) {
			int b = in.read();
			if (b < 0)
				return null;
			if (b == '\n') {
				String s = buf.toString();
				buf.setLength(0);
				return s;
			}
			if (b == '\r')
				continue;
			if (buf.length() >= MAX_LINE)
				throw new IOException("line longer than " + MAX_LINE + " characters");
			buf.append((char) (b & 0x7f));
		}
	}

	private void serveClient(Socket client, ClientCtx ctx) {
		getLogger().info("iiwa_ros2: client #" + ctx.id + " connected from " + ctx.addr);
		boolean tooMany;
		synchronized (lock) {
			clientCount++;
			tooMany = clientCount > MAX_CMD_CLIENTS;
			if (!tooMany)
				commandClient = ctx.addr;
		}
		try {
			client.setTcpNoDelay(true);
			client.setSoTimeout(1000);
			if (tooMany) {
				// protect the controller: limited number of command connections
				client.getOutputStream().write(("ERR too many connections (max " + MAX_CMD_CLIENTS + ")\n").getBytes("US-ASCII"));
				return;
			}
			InputStream in = new BufferedInputStream(client.getInputStream());
			StringBuilder buf = new StringBuilder(128);
			PrintWriter out = new PrintWriter(client.getOutputStream(), true);
			while (running) {
				String line;
				try {
					line = readLineLimited(in, buf);
				} catch (SocketTimeoutException e) {
					continue;   // partial line stays in buf
				}
				if (line == null)
					break;
				line = line.trim();
				if (line.length() == 0)
					continue;
				String reply;
				try {
					reply = handle(line, ctx);
				} catch (Exception e) {
					reply = "ERR " + e.getClass().getSimpleName() + ": " + e.getMessage();
					lastError = "exception";
					String shown = line.toUpperCase(Locale.US).startsWith("DEV_LOGIN") ? "DEV_LOGIN ******" : line;
					getLogger().warn("iiwa_ros2: '" + shown + "' -> " + reply);
				}
				out.print(reply + "\n");
				out.flush();
			}
		} catch (IOException e) {
			getLogger().warn("iiwa_ros2: client #" + ctx.id + " error: " + e);
		} finally {
			closeQuietly(client);
			// safety: a lost connection must not leave the robot streaming or running its program
			synchronized (lock) {
				if (servoOwner == ctx.id && (servo != null || servoLin != null || progRunning))
					stopAll();
				clientCount--;
				if (clientCount <= 0) {
					clientCount = 0;
					commandClient = "none";
				}
			}
			getLogger().info("iiwa_ros2: client #" + ctx.id + " disconnected");
		}
	}

	private void stateLoop() {
		try {
			stateServer = new ServerSocket(statePort);
			stateServer.setSoTimeout(1000);
		} catch (IOException e) {
			getLogger().error("iiwa_ros2: cannot open state port " + statePort + ": " + e);
			return;
		}
		while (running) {
			Socket client = null;
			try {
				client = stateServer.accept();
			} catch (SocketTimeoutException e) {
				continue;
			} catch (IOException e) {
				continue;
			}
			final Socket c = client;
			Thread th = new Thread(new Runnable() {
				public void run() {
					streamState(c);
				}
			}, "iiwa_ros2_state_client");
			th.setDaemon(true);
			th.start();
		}
	}

	private void streamState(Socket client) {
		synchronized (lock) {
			stateClients++;
		}
		try {
			if (stateClients > MAX_STATE_CLIENTS)
				return;   // protect the controller: limited number of state streams
			client.setTcpNoDelay(true);
			OutputStream out = client.getOutputStream();
			while (running) {
				long t0 = System.currentTimeMillis();
				out.write((buildState() + "\n").getBytes("US-ASCII"));
				out.flush();
				long period = 1000L / Math.max(1, Math.min(500, stateRateHz));
				long sleep = period - (System.currentTimeMillis() - t0);
				if (sleep > 0)
					ThreadUtil.milliSleep(sleep);
			}
		} catch (IOException e) {
			// client went away
		} finally {
			closeQuietly(client);
			synchronized (lock) {
				stateClients--;
			}
		}
	}

	/**
	 * S t_ms q1..q7 tau_meas1..7 tau_ext1..7 x y z a b c fx fy fz mx my mz
	 *   mode ready motion_active override error
	 */
	private String buildState() {
		JointPosition q = lbr.getCurrentJointPosition();
		TorqueSensorData tm = lbr.getMeasuredTorque();
		TorqueSensorData te = lbr.getExternalTorque();
		ObjectFrame f = tcp;
		Frame p = lbr.getCurrentCartesianPosition(f);
		ForceSensorData w = lbr.getExternalForceTorque(f);
		double[] tmv = tm.getTorqueValues();
		double[] tev = te.getTorqueValues();

		StringBuilder sb = new StringBuilder(512);
		sb.append("S ").append(System.currentTimeMillis());
		for (int i = 0; i < 7; i++)
			num(sb, q.get(i));
		for (int i = 0; i < 7; i++)
			num(sb, tmv[i]);
		for (int i = 0; i < 7; i++)
			num(sb, tev[i]);
		num(sb, p.getX());
		num(sb, p.getY());
		num(sb, p.getZ());
		num(sb, p.getAlphaRad());
		num(sb, p.getBetaRad());
		num(sb, p.getGammaRad());
		num(sb, w.getForce().getX());
		num(sb, w.getForce().getY());
		num(sb, w.getForce().getZ());
		num(sb, w.getTorque().getX());
		num(sb, w.getTorque().getY());
		num(sb, w.getTorque().getZ());
		sb.append(' ').append(mode);
		sb.append(' ').append(lbr.isReadyToMove() ? 1 : 0);
		sb.append(' ').append(lbr.hasActiveMotionCommand() ? 1 : 0);
		num(sb, getApplicationControl().getApplicationOverride());
		sb.append(' ').append(lastError);
		return sb.toString();
	}

	private static void num(StringBuilder sb, double v) {
		sb.append(' ').append(String.format(Locale.US, "%.6f", v));
	}

	// ==================================================================
	// command dispatcher
	// ==================================================================

	/** Commands that change limits / control behaviour: developer mode required. */
	private static final String[] DEV_COMMANDS = new String[] { "SET_JOINT_SPEED", "SET_CART_SPEED",
			"SET_STATE_RATE", "SET_PAYLOAD", "SET_TCP", "SET_CONTROL_MODE", "SET_FORCE", "SET_FORCE_CAPS",
			"SET_FORCE_LIMITS", "SET_FORCE_STOP" };

	private static final String DEV_REQUIRED = "ERR developer mode required (DEV_LOGIN password)";

	private static boolean isProtectedSetting(String key) {
		return !key.equals("override");   // students may always slow the robot down
	}

	private String handle(String line, ClientCtx ctx) {
		String[] t = line.split("\\s+");
		String c = t[0].toUpperCase(Locale.US);

		// ROS lock (SmartPad key): ROS may only read and stop
		if (rosLocked && !(c.equals("PING") || c.equals("STOP") || c.equals("SERVO_STOP")
				|| c.equals("FREEDRIVE_STOP") || c.equals("CLEAR_ERROR") || c.equals("GET_STATE")
				|| c.equals("GET_CONFIG") || c.equals("LIST") || c.equals("GET") || c.equals("PROG_STOP")
				|| c.equals("PROG_STATUS") || c.equals("DEV_LOGIN") || c.equals("DEV_LOGOUT")))
			return "ERR locked on the SmartPad (key bar 'ROS2 force' -> ROS LOCK)";

		for (int i = 0; i < DEV_COMMANDS.length; i++)
			if (c.equals(DEV_COMMANDS[i]) && !ctx.dev)
				return DEV_REQUIRED;

		if (c.equals("PING"))
			return "OK " + VERSION;

		// ---------------- developer mode ----------------
		if (c.equals("DEV_LOGIN")) {
			synchronized (lock) {
				if (System.currentTimeMillis() < devLockedUntil)
					return "ERR too many wrong passwords, try again in 60 s";
			}
			if (t.length >= 2 && DEV_PASSWORD_SHA256.equals(sha256(t[1]))) {
				synchronized (lock) {
					devFailures = 0;
				}
				ctx.dev = true;
				getLogger().info("iiwa_ros2: developer mode ON for client #" + ctx.id + " (" + ctx.addr + ")");
				return "OK developer mode on";
			}
			synchronized (lock) {
				if (++devFailures >= 5) {
					devFailures = 0;
					devLockedUntil = System.currentTimeMillis() + 60000L;
				}
			}
			ThreadUtil.milliSleep(1000);   // slow down guessing
			getLogger().warn("iiwa_ros2: wrong developer password from " + ctx.addr);
			return "ERR wrong password";
		}
		if (c.equals("DEV_LOGOUT")) {
			ctx.dev = false;
			return "OK developer mode off";
		}

		// ---------------- generic settings (same as SmartPad process data) ----------------
		if (c.equals("LIST") || c.equals("GET_CONFIG"))
			return "OK " + config() + " dev=" + (ctx.dev ? 1 : 0);
		if (c.equals("GET")) {
			if (t.length < 2)
				return "ERR usage: GET key";
			Object v = getSetting(t[1].toLowerCase(Locale.US));
			return v == null ? "ERR unknown setting '" + t[1] + "'" : "OK " + t[1].toLowerCase(Locale.US) + "=" + v;
		}
		if (c.equals("SET")) {
			if (t.length < 3)
				return "ERR usage: SET key value";
			String k = t[1].toLowerCase(Locale.US);
			if (isProtectedSetting(k) && !ctx.dev)
				return DEV_REQUIRED;
			String err;
			synchronized (lock) {
				err = applySetting(k, t[2]);
			}
			return err == null ? "OK " + k + "=" + getSetting(k) : "ERR " + err;
		}

		// ---------------- program mode ----------------
		if (c.equals("PROG_CLEAR")) {
			synchronized (lock) {
				if (progRunning)
					return "ERR program is running (PROG_STOP first)";
				program.clear();
			}
			return "OK";
		}
		if (c.equals("PROG_ADD"))
			return progAdd(t);
		if (c.equals("PROG_RUN")) {
			String r = progRun(t.length > 1 ? (int) clamp(Math.round(args(t, 1)[0]), 0, 100000) : 1);
			if (r.startsWith("OK"))
				servoOwner = ctx.id;
			return r;
		}
		if (c.equals("PROG_STOP")) {
			synchronized (lock) {
				if (progRunning) {
					stopAll();
					progResult = "stopped";
				}
			}
			return "OK";
		}
		if (c.equals("PROG_STATUS"))
			return String.format(Locale.US, "OK running=%d step=%d steps=%d loop=%d loops=%d result=%s",
					progRunning ? 1 : 0, progStep + 1, progSteps, progLoop, progLoops, progResult);
		if (c.equals("STOP")) {
			synchronized (lock) {
				stopAll();
			}
			return "OK";
		}
		if (c.equals("CLEAR_ERROR")) {
			lastError = "none";
			return "OK";
		}
		if (c.equals("GET_STATE"))
			return "OK " + buildState();

		// ---------------- point-to-point / linear motions ----------------
		if (c.equals("MOVE_JOINT"))
			return moveJoint(args(t, 7));
		if (c.equals("MOVE_CART_PTP"))
			return moveCart(args(t, 6), false);
		if (c.equals("MOVE_LIN"))
			return moveCart(args(t, 6), true);
		if (c.equals("MOVE_LIN_REL"))
			return moveLinRel(args(t, 6));

		// ---------------- streaming (servo) ----------------
		if (c.equals("SERVO_JOINT")) {
			String r = servoJoint(args(t, 7));
			if (r.startsWith("OK"))
				servoOwner = ctx.id;
			return r;
		}
		if (c.equals("SERVO_TWIST")) {
			String r = servoTwist(args(t, 7));
			if (r.startsWith("OK"))
				servoOwner = ctx.id;
			return r;
		}
		if (c.equals("SERVO_STOP")) {
			synchronized (lock) {
				stopAll();
			}
			return "OK";
		}

		// ---------------- speeds ----------------
		if (c.equals("SET_JOINT_SPEED")) {        // vel_rel acc_rel (0..1)
			double[] a = args(t, 2);
			jointVelRel = clamp(a[0], 0.01, 1.0);
			jointAccRel = clamp(a[1], 0.01, 1.0);
			return "OK " + config();
		}
		if (c.equals("SET_CART_SPEED")) {         // mm/s mm/s^2 rad/s
			double[] a = args(t, 3);
			cartVel = clamp(a[0], 1.0, 1000.0);
			cartAcc = clamp(a[1], 1.0, 2000.0);
			cartOriVel = clamp(a[2], 0.01, 3.0);
			return "OK " + config();
		}
		if (c.equals("SET_OVERRIDE")) {           // 0..1, applies immediately
			double[] a = args(t, 1);
			getApplicationControl().setApplicationOverride(clamp(a[0], 0.01, 1.0));
			return "OK " + config();
		}
		if (c.equals("SET_STATE_RATE")) {
			double[] a = args(t, 1);
			stateRateHz = (int) clamp(a[0], 1, 500);
			return "OK";
		}

		// ---------------- payload / TCP ----------------
		if (c.equals("SET_PAYLOAD")) {            // mass cx cy cz [jx jy jz]
			if (t.length != 5 && t.length != 8)
				return "ERR usage: SET_PAYLOAD mass_kg cog_x_mm cog_y_mm cog_z_mm [Jx Jy Jz kgm2]";
			double[] a = args(t, t.length - 1);
			if (a[0] < 0 || a[0] > 7.0)
				return "ERR mass must be 0..7 kg (iiwa 7 R800 rated payload)";
			synchronized (lock) {
				if (!"idle".equals(mode))
					return "ERR robot must be idle (send STOP first)";
				payloadMass = a[0];
				payloadCog = new double[] { a[1], a[2], a[3] };
				payloadInertia = a.length == 7 ? new double[] { a[4], a[5], a[6] } : new double[] { 0, 0, 0 };
				rebuildTool();
			}
			return "OK " + config();
		}
		if (c.equals("SET_TCP")) {                // x y z a b c (mm, rad)
			double[] a = args(t, 6);
			synchronized (lock) {
				if (!"idle".equals(mode))
					return "ERR robot must be idle (send STOP first)";
				tcpOffset = a;
				rebuildTool();
			}
			return "OK " + config();
		}

		// ---------------- control mode ----------------
		if (c.equals("SET_CONTROL_MODE"))
			return setControlMode(t);

		// ---------------- force control (cartesian_impedance) ----------------
		if (c.equals("SET_FORCE")) {              // fx fy fz tx ty tz  (N, Nm, TCP frame)
			double[] a = args(t, 6);
			synchronized (lock) {
				double fc = addForceCap, tc = addTorqueCap;
				addWrench = new double[] { clamp(a[0], -fc, fc), clamp(a[1], -fc, fc), clamp(a[2], -fc, fc),
						clamp(a[3], -tc, tc), clamp(a[4], -tc, tc), clamp(a[5], -tc, tc) };
				return applyForceSettings();
			}
		}
		if (c.equals("SET_FORCE_CAPS")) {         // max_force_N max_torque_Nm (caps for SET_FORCE)
			double[] a = args(t, 2);
			synchronized (lock) {
				addForceCap = clamp(a[0], 0, HARD_MAX_ADD_FORCE);
				addTorqueCap = clamp(a[1], 0, HARD_MAX_ADD_TORQUE);
				// shrink an active force if the new caps are lower (takes effect on next SET_FORCE / HOLD)
				for (int i = 0; i < 3; i++)
					addWrench[i] = clamp(addWrench[i], -addForceCap, addForceCap);
				for (int i = 3; i < 6; i++)
					addWrench[i] = clamp(addWrench[i], -addTorqueCap, addTorqueCap);
			}
			return "OK " + config();
		}
		if (c.equals("SET_FORCE_LIMITS")) {       // max_force_N stop(0|1) dev_x dev_y dev_z (mm), 0 = off
			double[] a = args(t, 5);
			synchronized (lock) {
				maxCtrlForce = clamp(a[0], 0, 500);
				maxCtrlForceStop = a[1] != 0.0;
				maxPathDev = new double[] { clamp(a[2], 0, 1000), clamp(a[3], 0, 1000), clamp(a[4], 0, 1000) };
				return applyForceSettings();
			}
		}
		if (c.equals("SET_FORCE_STOP")) {         // threshold_N [all|x|y|z], 0 = off; used by MOVE_* commands
			double[] a = args(t, 1);
			String axis = t.length > 2 ? t[2].toLowerCase(Locale.US) : "all";
			if (!axis.equals("all") && !axis.equals("x") && !axis.equals("y") && !axis.equals("z"))
				return "ERR axis must be all|x|y|z";
			synchronized (lock) {
				forceStopThreshold = clamp(a[0], 0, HARD_MAX_FORCE_STOP);
				forceStopAxis = axis;
			}
			return "OK " + config();
		}
		if (c.equals("HOLD")) {
			synchronized (lock) {
				return hold();
			}
		}

		// ---------------- freedrive ----------------
		if (c.equals("FREEDRIVE_START"))
			return freedriveStart(t);
		if (c.equals("FREEDRIVE_STOP")) {
			synchronized (lock) {
				if ("freedrive".equals(mode))
					stopAll();
			}
			return "OK";
		}

		return "ERR unknown command '" + t[0] + "'";
	}

	// ==================================================================
	// motions
	// ==================================================================

	private String moveJoint(double[] q) {
		for (int i = 0; i < 7; i++)
			if (q[i] < minJoint.get(i) || q[i] > maxJoint.get(i))
				return "ERR joint " + (i + 1) + " out of limits";
		synchronized (lock) {
			if (!prepareForMotion())
				return "ERR robot not ready to move (check enabling/safety/T1 mode)";
			motion = startMotion(new MotionBatch(ptp(new JointPosition(q)).setJointVelocityRel(jointVelRel)
					.setJointAccelerationRel(jointAccRel)));
			mode = "motion";
		}
		return "OK";
	}

	private String moveCart(double[] p, boolean linear) {
		synchronized (lock) {
			if (!prepareForMotion())
				return "ERR robot not ready to move";
			// start from the current frame so the redundancy (E1 / status / turn)
			// information of the current configuration is kept
			Frame target = lbr.getCurrentCartesianPosition(tcp);
			target.setX(p[0]).setY(p[1]).setZ(p[2]);
			target.setAlphaRad(p[3]).setBetaRad(p[4]).setGammaRad(p[5]);
			if (linear)
				motion = startMotion(new MotionBatch(lin(target).setCartVelocity(cartVel)
						.setCartAcceleration(cartAcc)));
			else
				motion = startMotion(new MotionBatch(ptp(target).setJointVelocityRel(jointVelRel)
						.setJointAccelerationRel(jointAccRel)));
			mode = "motion";
		}
		return "OK";
	}

	private String moveLinRel(double[] d) {
		synchronized (lock) {
			if (!prepareForMotion())
				return "ERR robot not ready to move";
			motion = startMotion(new MotionBatch(linRel(d[0], d[1], d[2], d[3], d[4], d[5]).setCartVelocity(cartVel)
					.setCartAcceleration(cartAcc)));
			mode = "motion";
		}
		return "OK";
	}

	/** Must hold lock. Adds the force stop condition (if any) and starts the motion. */
	private IMotionContainer startMotion(MotionBatch batch) {
		ICondition stop = forceStopCondition();
		if (stop != null)
			batch.breakWhen(stop);
		motionHasForceStop = stop != null;
		if ("force_stop".equals(lastError))
			lastError = "none"; // each new move reports its own force stop
		return tool.moveAsync(batch.setMode(controlMode));
	}

	private ICondition forceStopCondition() {
		if (forceStopThreshold <= 0.0)
			return null;
		if (forceStopAxis.equals("x"))
			return ForceCondition.createNormalForceCondition(tcp, CoordinateAxis.X, forceStopThreshold);
		if (forceStopAxis.equals("y"))
			return ForceCondition.createNormalForceCondition(tcp, CoordinateAxis.Y, forceStopThreshold);
		if (forceStopAxis.equals("z"))
			return ForceCondition.createNormalForceCondition(tcp, CoordinateAxis.Z, forceStopThreshold);
		return ForceCondition.createSpatialForceCondition(tcp, forceStopThreshold);
	}

	// ==================================================================
	// force control
	// ==================================================================

	/** Cartesian impedance mode built from the stored stiffness / force parameters. */
	private CartesianImpedanceControlMode buildCartImp() {
		CartesianImpedanceControlMode cim = new CartesianImpedanceControlMode();
		cim.parametrize(CartDOF.X).setStiffness(cartStiff[0]);
		cim.parametrize(CartDOF.Y).setStiffness(cartStiff[1]);
		cim.parametrize(CartDOF.Z).setStiffness(cartStiff[2]);
		cim.parametrize(CartDOF.ROT).setStiffness(cartStiff[3]);
		cim.parametrize(CartDOF.ALL).setDamping(cartDamp);
		// KUKA A,B,C = rotation about Z,Y,X  ->  tz, ty, tx
		cim.setAdditionalControlForce(addWrench[0], addWrench[1], addWrench[2], addWrench[5], addWrench[4], addWrench[3]);
		if (maxCtrlForce > 0.0)
			cim.parametrize(CartDOF.TRANSL).setMaxControlForce(maxCtrlForce, maxCtrlForceStop);
		if (maxPathDev[0] > 0.0)
			cim.parametrize(CartDOF.X).setMaxPathDeviation(maxPathDev[0]);
		if (maxPathDev[1] > 0.0)
			cim.parametrize(CartDOF.Y).setMaxPathDeviation(maxPathDev[1]);
		if (maxPathDev[2] > 0.0)
			cim.parametrize(CartDOF.Z).setMaxPathDeviation(maxPathDev[2]);
		return cim;
	}

	/**
	 * Re-applies the force settings. Only allowed in cartesian_impedance mode
	 * and while idle or holding; a running HOLD is restarted with the new values.
	 */
	private String applyForceSettings() {
		if (!"cartesian_impedance".equals(controlModeName))
			return "ERR switch to cartesian_impedance first (SET_CONTROL_MODE cartesian_impedance ...)";
		boolean wasHolding = "hold".equals(mode);
		if (!wasHolding && !"idle".equals(mode))
			return "ERR robot must be idle or in HOLD (send STOP first)";
		controlMode = buildCartImp();
		if (wasHolding)
			return hold();
		return "OK " + config();
	}

	/** Hold the current pose with the current control mode (applies the extra force). Ends with STOP. */
	private String hold() {
		if (!prepareForMotion())
			return "ERR robot not ready to move";
		motion = tool.moveAsync(new PositionHold(controlMode, -1, TimeUnit.SECONDS));
		motionHasForceStop = false;
		mode = "hold";
		return "OK " + config();
	}

	/** Stream a joint target (rad). Starts SmartServo on first call. */
	private String servoJoint(double[] q) {
		for (int i = 0; i < 7; i++)
			q[i] = clamp(q[i], minJoint.get(i) + 0.01, maxJoint.get(i) - 0.01);
		synchronized (lock) {
			if (servo == null) {
				if (!prepareForMotion())
					return "ERR robot not ready to move";
				SmartServo ss = new SmartServo(lbr.getCurrentJointPosition());
				ss.setJointVelocityRel(jointVelRel);
				ss.setJointAccelerationRel(jointAccRel);
				ss.setMinimumTrajectoryExecutionTime(servoMinTime);
				ss.setTimeoutAfterGoalReach(300);
				if (!(controlMode instanceof PositionControlMode))
					SmartServo.validateForImpedanceMode(lbr);
				tool.moveAsync(ss.setMode(controlMode));
				servo = ss.getRuntime(true);
				mode = "servo_joint";
			}
			servo.setDestination(new JointPosition(q));
		}
		return "OK";
	}

	/**
	 * Cartesian velocity streaming: vx vy vz (mm/s, robot base frame),
	 * wx wy wz (rad/s, TCP frame), dt (s). The target is integrated here and
	 * sent to SmartServoLIN. The ROS driver sends this at a fixed rate and a
	 * zero twist when the command times out.
	 */
	private String servoTwist(double[] v) {
		double dt = clamp(v[6], 0.001, 0.1);
		synchronized (lock) {
			if (servoLin == null) {
				if (!prepareForMotion())
					return "ERR robot not ready to move";
				Frame start = lbr.getCurrentCartesianPosition(tcp);
				SmartServoLIN sl = new SmartServoLIN(start);
				sl.setMinimumTrajectoryExecutionTime(servoMinTime);
				sl.setTimeoutAfterGoalReach(300);
				if (!(controlMode instanceof PositionControlMode))
					SmartServo.validateForImpedanceMode(lbr);
				tool.moveAsync(sl.setMode(controlMode));
				servoLin = sl.getRuntime(true);
				servoLin.setMaxTranslationVelocity(new double[] { cartVel, cartVel, cartVel });
				servoLin.setMaxOrientationVelocity(new double[] { cartOriVel, cartOriVel, cartOriVel });
				servoLinTarget = lbr.getCurrentCartesianPosition(tcp);
				mode = "servo_cart";
			}
			// do not let the target run away from the real robot (max twistMaxLead mm)
			Frame now = lbr.getCurrentCartesianPosition(tcp);
			double ex = servoLinTarget.getX() - now.getX();
			double ey = servoLinTarget.getY() - now.getY();
			double ez = servoLinTarget.getZ() - now.getZ();
			if (Math.sqrt(ex * ex + ey * ey + ez * ez) < twistMaxLead) {
				servoLinTarget.setX(servoLinTarget.getX() + clamp(v[0], -cartVel, cartVel) * dt);
				servoLinTarget.setY(servoLinTarget.getY() + clamp(v[1], -cartVel, cartVel) * dt);
				servoLinTarget.setZ(servoLinTarget.getZ() + clamp(v[2], -cartVel, cartVel) * dt);
			}
			double wx = clamp(v[3], -cartOriVel, cartOriVel) * dt;
			double wy = clamp(v[4], -cartOriVel, cartOriVel) * dt;
			double wz = clamp(v[5], -cartOriVel, cartOriVel) * dt;
			if (wx != 0 || wy != 0 || wz != 0)
				servoLinTarget = servoLinTarget.transform(Transformation.ofRad(0, 0, 0, wz, wy, wx));
			servoLin.setDestination(servoLinTarget);
		}
		return "OK";
	}

	// ==================================================================
	// program mode (teach-in programs, e.g. from the web pendant)
	// ==================================================================

	/**
	 * PROG_ADD PTP_J  speed blend q1..q7          (rad)
	 * PROG_ADD PTP_C  speed blend x y z a b c     (mm, rad, robot base)
	 * PROG_ADD LIN    speed blend x y z a b c
	 * PROG_ADD LIN_REL speed blend dx dy dz da db dc   (TCP frame)
	 * PROG_ADD CIRC   speed blend ax ay az  x y z a b c   (auxiliary point, end pose)
	 * PROG_ADD WAIT   seconds
	 * speed = 0.01..1 of the configured speed, blend = mm (0 = exact stop).
	 */
	private String progAdd(String[] t) {
		if (t.length < 2)
			return "ERR usage: PROG_ADD PTP_J|PTP_C|LIN|LIN_REL|CIRC|WAIT ...";
		String type = t[1].toUpperCase(Locale.US);
		int n;
		if (type.equals("PTP_J")) n = 7;
		else if (type.equals("PTP_C") || type.equals("LIN") || type.equals("LIN_REL")) n = 6;
		else if (type.equals("CIRC")) n = 9;
		else if (type.equals("WAIT")) n = 0;
		else return "ERR unknown step type '" + t[1] + "'";
		Step s = new Step();
		s.type = type;
		if (type.equals("WAIT")) {
			double[] a = args(t, 1, 1);
			s.v = new double[] { clamp(a[0], 0.0, 3600.0) };
		} else {
			double[] a = args(t, 1, 2 + n);
			s.speed = clamp(a[0], 0.01, 1.0);
			s.blend = clamp(a[1], 0.0, 200.0);
			s.v = new double[n];
			System.arraycopy(a, 2, s.v, 0, n);
			if (type.equals("PTP_J"))
				for (int i = 0; i < 7; i++)
					if (s.v[i] < minJoint.get(i) || s.v[i] > maxJoint.get(i))
						return "ERR joint " + (i + 1) + " out of limits";
			if (!type.equals("PTP_J"))
				for (int i = 0; i < n; i++)
					if (Math.abs(s.v[i]) > 2000.0)   // mm (positions) or rad (angles): far outside the 0.8 m reach
						return "ERR value " + s.v[i] + " out of range";
		}
		synchronized (lock) {
			if (progRunning)
				return "ERR program is running (PROG_STOP first)";
			if (program.size() >= 500)
				return "ERR program too long (max 500 steps)";
			program.add(s);
			return "OK " + program.size();
		}
	}

	/** PROG_RUN [loops], loops 0 = repeat until PROG_STOP. */
	private String progRun(int loops) {
		final Step[] steps;
		final int gen;
		synchronized (lock) {
			if (program.isEmpty())
				return "ERR program is empty";
			if (progRunning)
				return "ERR program already running";
			if (!prepareForMotion())
				return "ERR robot not ready to move (check enabling switch / mode)";
			steps = program.toArray(new Step[program.size()]);
			progSteps = steps.length;
			progLoops = Math.max(0, loops);
			progLoop = 0;
			progStep = -1;
			progPrev = null;
			progLast = null;
			progResult = "running";
			progRunning = true;
			gen = ++progGen;
			mode = "program";
		}
		Thread th = new Thread(new Runnable() {
			public void run() {
				programLoop(steps, gen);
			}
		}, "iiwa_ros2_program");
		th.setDaemon(true);
		th.start();
		getLogger().info("iiwa_ros2: program started (" + steps.length + " steps, loops "
				+ (loops <= 0 ? "endless" : String.valueOf(loops)) + ")");
		return "OK " + steps.length + " steps";
	}

	private boolean progAlive(int gen) {
		return progRunning && gen == progGen && running;
	}

	private void waitFinished(IMotionContainer c, int gen) {
		while (c != null && !c.isFinished() && progAlive(gen))
			ThreadUtil.milliSleep(5);
	}

	private static boolean firedBreak(IMotionContainer c) {
		try {
			return c != null && c.isFinished() && c.getFiredBreakConditionInfo() != null;
		} catch (Exception e) {
			return false;
		}
	}

	private void programLoop(Step[] steps, int gen) {
		String result = "done";
		try {
			for (int loop = 0; progAlive(gen) && (progLoops == 0 || loop < progLoops); loop++) {
				progLoop = loop + 1;
				for (int i = 0; i < steps.length && progAlive(gen); i++) {
					progStep = i;
					Step s = steps[i];
					if (s.type.equals("WAIT")) {
						waitFinished(progLast, gen);
						long end = System.currentTimeMillis() + (long) (s.v[0] * 1000.0);
						while (progAlive(gen) && System.currentTimeMillis() < end)
							ThreadUtil.milliSleep(10);
						continue;
					}
					// keep at most two motions queued: enough for blending, small enough to stop quickly
					waitFinished(progPrev, gen);
					if (firedBreak(progPrev) || firedBreak(progLast)) {
						result = "force_stop";
						break;
					}
					synchronized (lock) {
						if (!progAlive(gen))
							break;
						IMotionContainer m = startStep(s);
						progPrev = progLast;
						progLast = m;
					}
				}
				if ("force_stop".equals(result))
					break;
			}
			waitFinished(progPrev, gen);
			waitFinished(progLast, gen);
			if (firedBreak(progPrev) || firedBreak(progLast))
				result = "force_stop";
		} catch (Exception e) {
			result = "error";
			getLogger().warn("iiwa_ros2: program step " + (progStep + 1) + " failed: " + e.getMessage());
		}
		synchronized (lock) {
			if (gen != progGen)
				return;   // a newer program owns the state now
			if (!progRunning) {
				if ("running".equals(progResult))
					progResult = "stopped";
			} else {
				progResult = result;
				if ("force_stop".equals(result)) {
					lastError = "force_stop";
					for (IMotionContainer c : new IMotionContainer[] { progPrev, progLast })
						if (c != null && !c.isFinished())
							c.cancel();
				}
			}
			progRunning = false;
			progStep = -1;
			progPrev = null;
			progLast = null;
			if ("program".equals(mode))
				mode = "idle";
		}
		getLogger().info("iiwa_ros2: program finished: " + progResult);
	}

	/** Must hold lock. Builds and starts one program motion (queued behind the previous one). */
	private IMotionContainer startStep(Step s) {
		ICondition stop = forceStopCondition();
		double jv = clamp(jointVelRel * s.speed, 0.01, 1.0);
		double cv = Math.max(1.0, cartVel * s.speed);
		double[] v = s.v;
		if (s.type.equals("PTP_J")) {
			PTP m = ptp(new JointPosition(v)).setJointVelocityRel(jv).setJointAccelerationRel(jointAccRel);
			if (s.blend > 0) m.setBlendingCart(s.blend);
			if (stop != null) m.breakWhen(stop);
			return tool.moveAsync(m.setMode(controlMode));
		}
		if (s.type.equals("PTP_C")) {
			CartesianPTP m = ptp(new Frame(v[0], v[1], v[2], v[3], v[4], v[5])).setJointVelocityRel(jv)
					.setJointAccelerationRel(jointAccRel);
			if (s.blend > 0) m.setBlendingCart(s.blend);
			if (stop != null) m.breakWhen(stop);
			return tool.moveAsync(m.setMode(controlMode));
		}
		if (s.type.equals("LIN")) {
			LIN m = lin(new Frame(v[0], v[1], v[2], v[3], v[4], v[5])).setCartVelocity(cv).setCartAcceleration(cartAcc);
			if (s.blend > 0) m.setBlendingCart(s.blend);
			if (stop != null) m.breakWhen(stop);
			return tool.moveAsync(m.setMode(controlMode));
		}
		if (s.type.equals("LIN_REL")) {
			RelativeLIN m = linRel(v[0], v[1], v[2], v[3], v[4], v[5]).setCartVelocity(cv).setCartAcceleration(cartAcc);
			if (s.blend > 0) m.setBlendingCart(s.blend);
			if (stop != null) m.breakWhen(stop);
			return tool.moveAsync(m.setMode(controlMode));
		}
		// CIRC: auxiliary point keeps the end orientation
		Frame end = new Frame(v[3], v[4], v[5], v[6], v[7], v[8]);
		Frame aux = new Frame(v[0], v[1], v[2], v[6], v[7], v[8]);
		CIRC m = circ(aux, end).setCartVelocity(cv).setCartAcceleration(cartAcc);
		if (s.blend > 0) m.setBlendingCart(s.blend);
		if (stop != null) m.breakWhen(stop);
		return tool.moveAsync(m.setMode(controlMode));
	}

	private static String sha256(String s) {
		try {
			MessageDigest md = MessageDigest.getInstance("SHA-256");
			byte[] h = md.digest(s.getBytes("UTF-8"));
			StringBuilder sb = new StringBuilder();
			for (int i = 0; i < h.length; i++)
				sb.append(String.format("%02x", Integer.valueOf(h[i] & 0xff)));
			return sb.toString();
		} catch (Exception e) {
			return "";
		}
	}

	// ==================================================================
	// freedrive (like UR "freedrive")
	// ==================================================================

	/**
	 * FREEDRIVE_START [impedance [stiffness_Nm_per_rad] | handguiding]
	 * (without arguments: settings freedrive_type / freedrive_stiffness / freedrive_damping)
	 * <ul>
	 * <li>impedance (default): joint impedance with very low stiffness, robot
	 * floats under gravity compensation and you push it by hand. Needs a
	 * correct payload (SET_PAYLOAD) or the robot will sag / drift.</li>
	 * <li>handguiding: KUKA HRC hand guiding. Needs the hand guiding enabling
	 * device (e.g. Media Flange Touch button) configured in the safety
	 * configuration. Ends when the enabling button is released.</li>
	 * </ul>
	 */
	private String freedriveStart(String[] t) {
		String kind = t.length > 1 ? t[1].toLowerCase(Locale.US) : freedriveType;
		synchronized (lock) {
			if (!kind.equals("handguiding") && !kind.equals("impedance"))
				return "ERR usage: FREEDRIVE_START [impedance [stiffness] | handguiding]";
			if (!prepareForMotion())
				return "ERR robot not ready to move";
			if (kind.equals("handguiding")) {
				motion = tool.moveAsync(handGuiding());
			} else if (kind.equals("impedance")) {
				double k = t.length > 2 ? clamp(args(t, 1, 1)[0], 0.0, 300.0) : freedriveStiffness;   // rejects NaN
				JointImpedanceControlMode jm = new JointImpedanceControlMode(k, k, k, k, k, k, k);
				jm.setDampingForAllJoints(freedriveDamping);
				motion = tool.moveAsync(new PositionHold(jm, -1, TimeUnit.SECONDS));
			} else {
				return "ERR usage: FREEDRIVE_START [impedance [stiffness] | handguiding]";
			}
			mode = "freedrive";
		}
		return "OK";
	}

	// ==================================================================
	// control modes
	// ==================================================================

	/**
	 * SET_CONTROL_MODE position
	 * SET_CONTROL_MODE joint_impedance k1..k7 damping
	 * SET_CONTROL_MODE cartesian_impedance kx ky kz krot damping
	 */
	private String setControlMode(String[] t) {
		if (t.length < 2)
			return "ERR usage: SET_CONTROL_MODE position|joint_impedance|cartesian_impedance ...";
		String m = t[1].toLowerCase(Locale.US);
		IMotionControlMode cm;
		if (m.equals("position")) {
			cm = new PositionControlMode();
		} else if (m.equals("joint_impedance")) {
			double[] a = args(t, 1, 8);
			JointImpedanceControlMode jm = new JointImpedanceControlMode(
					clamp(a[0], 0, 5000), clamp(a[1], 0, 5000), clamp(a[2], 0, 5000), clamp(a[3], 0, 5000),
					clamp(a[4], 0, 5000), clamp(a[5], 0, 5000), clamp(a[6], 0, 5000));
			jm.setDampingForAllJoints(clamp(a[7], 0.1, 1.0));
			cm = jm;
		} else if (m.equals("cartesian_impedance")) {
			double[] a = args(t, 1, 5);
			synchronized (lock) {
				if (!"idle".equals(mode))
					return "ERR robot must be idle (send STOP first)";
				cartStiff = new double[] { clamp(a[0], 0, 5000), clamp(a[1], 0, 5000), clamp(a[2], 0, 5000),
						clamp(a[3], 0, 300) };
				cartDamp = clamp(a[4], 0.1, 1.0);
			}
			cm = buildCartImp(); // keeps the force settings from SET_FORCE / SET_FORCE_LIMITS
		} else {
			return "ERR unknown control mode '" + t[1] + "'";
		}
		synchronized (lock) {
			if (!"idle".equals(mode))
				return "ERR robot must be idle (send STOP first)";
			controlMode = cm;
			controlModeName = m;
			// safety: leaving Cartesian impedance clears the extra force, so it never comes back unexpectedly
			if (!m.equals("cartesian_impedance"))
				addWrench = new double[] { 0, 0, 0, 0, 0, 0 };
		}
		return "OK " + config();
	}

	// ==================================================================
	// helpers
	// ==================================================================

	/** Must hold lock. Stops streaming / freedrive before a new motion. */
	private boolean prepareForMotion() {
		if (servo != null || servoLin != null || progRunning || "freedrive".equals(mode))
			stopAll();
		if (motion != null && !motion.isFinished())
			motion.cancel();
		motion = null;
		return lbr.isReadyToMove();
	}

	/** Must hold lock (or be called on shutdown). */
	private void stopAll() {
		if (servo != null) {
			try {
				servo.stopMotion();
			} catch (Exception e) {
				// ignore
			}
		}
		if (servoLin != null) {
			try {
				servoLin.stopMotion();
			} catch (Exception e) {
				// ignore
			}
		}
		if (motion != null && !motion.isFinished())
			motion.cancel();
		if (progRunning) {
			progRunning = false;   // program thread sees this and exits
			if ("running".equals(progResult))
				progResult = "stopped";
		}
		if (progLast != null && !progLast.isFinished())
			progLast.cancel();
		if (progPrev != null && !progPrev.isFinished())
			progPrev.cancel();
		servo = null;
		servoLin = null;
		servoLinTarget = null;
		motion = null;
		mode = "idle";
	}

	/** Must hold lock. Creates a runtime tool carrying the payload and TCP. */
	private void rebuildTool() {
		if (tool != null)
			tool.detach();
		LoadData load = new LoadData(Math.max(payloadMass, 1e-4),
				Transformation.ofTranslation(payloadCog[0], payloadCog[1], payloadCog[2]),
				Inertia.of(payloadInertia[0], payloadInertia[1], payloadInertia[2]));
		tool = new Tool("iiwa_ros2_tool", load);
		tool.addDefaultMotionFrame("tcp", Transformation.ofRad(tcpOffset[0], tcpOffset[1], tcpOffset[2],
				tcpOffset[3], tcpOffset[4], tcpOffset[5]));
		tool.attachTo(lbr.getFlange());
		tcp = tool.getDefaultMotionFrame();
		getLogger().info(String.format(Locale.US, "iiwa_ros2: payload %.3f kg, cog [%.1f %.1f %.1f] mm, tcp [%.1f %.1f %.1f] mm",
				payloadMass, payloadCog[0], payloadCog[1], payloadCog[2], tcpOffset[0], tcpOffset[1], tcpOffset[2]));
	}

	/** All settings as "key=value" pairs (LIST / GET_CONFIG), plus read-only runtime values. */
	private String config() {
		StringBuilder sb = new StringBuilder(1024);
		for (int i = 0; i < SETTING_KEYS.length; i++)
			sb.append(SETTING_KEYS[i]).append('=').append(getSetting(SETTING_KEYS[i])).append(' ');
		sb.append(String.format(Locale.US,
				"control_mode=%s cart_stiff=%.0f,%.0f,%.0f,%.0f cart_damp=%.2f add_wrench=%.2f,%.2f,%.2f,%.2f,%.2f,%.2f "
						+ "max_ctrl_force=%.1f max_ctrl_stop=%d max_dev_mm=%.1f,%.1f,%.1f ros_lock=%d mode=%s",
				controlModeName, cartStiff[0], cartStiff[1], cartStiff[2], cartStiff[3], cartDamp,
				addWrench[0], addWrench[1], addWrench[2], addWrench[3], addWrench[4], addWrench[5],
				maxCtrlForce, maxCtrlForceStop ? 1 : 0, maxPathDev[0], maxPathDev[1], maxPathDev[2],
				rosLocked ? 1 : 0, mode));
		return sb.toString();
	}

	// ==================================================================
	// settings registry (shared by SmartPad process data and ROS SET/GET)
	// ==================================================================

	private static int axisIndex(String key) {
		char c = key.charAt(key.length() - 1);
		return c == 'x' ? 0 : (c == 'y' ? 1 : 2);
	}

	/** Current value of a setting, typed like its process data (Double / Integer / String). */
	private Object getSetting(String k) {
		if (k.equals("joint_vel_rel")) return Double.valueOf(jointVelRel);
		if (k.equals("joint_acc_rel")) return Double.valueOf(jointAccRel);
		if (k.equals("cart_vel")) return Double.valueOf(cartVel);
		if (k.equals("cart_acc")) return Double.valueOf(cartAcc);
		if (k.equals("cart_ori_vel")) return Double.valueOf(cartOriVel);
		if (k.equals("override")) return Double.valueOf(getApplicationControl().getApplicationOverride());
		if (k.equals("payload_mass")) return Double.valueOf(payloadMass);
		if (k.startsWith("payload_cog_")) return Double.valueOf(payloadCog[axisIndex(k)]);
		if (k.equals("payload_jx") || k.equals("payload_jy") || k.equals("payload_jz"))
			return Double.valueOf(payloadInertia[axisIndex(k)]);
		if (k.equals("tcp_x")) return Double.valueOf(tcpOffset[0]);
		if (k.equals("tcp_y")) return Double.valueOf(tcpOffset[1]);
		if (k.equals("tcp_z")) return Double.valueOf(tcpOffset[2]);
		if (k.equals("tcp_a")) return Double.valueOf(Math.toDegrees(tcpOffset[3]));
		if (k.equals("tcp_b")) return Double.valueOf(Math.toDegrees(tcpOffset[4]));
		if (k.equals("tcp_c")) return Double.valueOf(Math.toDegrees(tcpOffset[5]));
		if (k.equals("force_stop")) return Double.valueOf(forceStopThreshold);
		if (k.equals("force_stop_axis")) return forceStopAxis;
		if (k.equals("force_cap")) return Double.valueOf(addForceCap);
		if (k.equals("torque_cap")) return Double.valueOf(addTorqueCap);
		if (k.equals("freedrive_type")) return freedriveType;
		if (k.equals("freedrive_stiffness")) return Double.valueOf(freedriveStiffness);
		if (k.equals("freedrive_damping")) return Double.valueOf(freedriveDamping);
		if (k.equals("servo_min_time")) return Double.valueOf(servoMinTime);
		if (k.equals("twist_max_lead")) return Double.valueOf(twistMaxLead);
		if (k.equals("state_rate")) return Integer.valueOf(stateRateHz);
		if (k.equals("cmd_port")) return Integer.valueOf(cmdPort);
		if (k.equals("state_port")) return Integer.valueOf(statePort);
		return null;
	}

	/** Must hold lock. Applies one setting; returns null on success or an error text. */
	private String applySetting(String k, String value) {
		String v = value.trim();
		if (k.equals("force_stop_axis")) {
			String a = v.toLowerCase(Locale.US);
			if (!a.equals("all") && !a.equals("x") && !a.equals("y") && !a.equals("z"))
				return "force_stop_axis must be all|x|y|z";
			forceStopAxis = a;
			return null;
		}
		if (k.equals("freedrive_type")) {
			String a = v.toLowerCase(Locale.US);
			if (!a.equals("impedance") && !a.equals("handguiding"))
				return "freedrive_type must be impedance|handguiding";
			freedriveType = a;
			return null;
		}
		if (getSetting(k) == null)
			return "unknown setting '" + k + "'";
		double x;
		try {
			x = Double.parseDouble(v);
		} catch (NumberFormatException e) {
			return "invalid number '" + v + "' for " + k;
		}
		if (Double.isNaN(x) || Double.isInfinite(x))
			return "invalid number '" + v + "' for " + k;

		if (k.equals("joint_vel_rel")) jointVelRel = clamp(x, 0.01, 1.0);
		else if (k.equals("joint_acc_rel")) jointAccRel = clamp(x, 0.01, 1.0);
		else if (k.equals("cart_vel")) cartVel = clamp(x, 1.0, 1000.0);
		else if (k.equals("cart_acc")) cartAcc = clamp(x, 1.0, 2000.0);
		else if (k.equals("cart_ori_vel")) cartOriVel = clamp(x, 0.01, 3.0);
		else if (k.equals("override")) getApplicationControl().setApplicationOverride(clamp(x, 0.01, 1.0));
		else if (k.startsWith("payload_") || k.startsWith("tcp_")) {
			if (!loadingSettings && !"idle".equals(mode))
				return "robot must be idle to change " + k + " (stop it first)";
			if (k.equals("payload_mass")) {
				if (x < 0 || x > 7.0)
					return "payload_mass must be 0..7 kg (iiwa 7 R800 rated payload)";
				payloadMass = x;
			} else if (k.startsWith("payload_cog_")) payloadCog[axisIndex(k)] = clamp(x, -1000, 1000);
			else if (k.startsWith("payload_j")) payloadInertia[axisIndex(k)] = clamp(x, 0, 10);
			else if (k.equals("tcp_x")) tcpOffset[0] = clamp(x, -2000, 2000);
			else if (k.equals("tcp_y")) tcpOffset[1] = clamp(x, -2000, 2000);
			else if (k.equals("tcp_z")) tcpOffset[2] = clamp(x, -2000, 2000);
			else if (k.equals("tcp_a")) tcpOffset[3] = Math.toRadians(clamp(x, -360, 360));
			else if (k.equals("tcp_b")) tcpOffset[4] = Math.toRadians(clamp(x, -360, 360));
			else if (k.equals("tcp_c")) tcpOffset[5] = Math.toRadians(clamp(x, -360, 360));
			if (!loadingSettings)
				rebuildTool();
		}
		else if (k.equals("force_stop")) forceStopThreshold = clamp(x, 0, HARD_MAX_FORCE_STOP);
		else if (k.equals("force_cap") || k.equals("torque_cap")) {
			if (k.equals("force_cap")) addForceCap = clamp(x, 0, HARD_MAX_ADD_FORCE);
			else addTorqueCap = clamp(x, 0, HARD_MAX_ADD_TORQUE);
			for (int i = 0; i < 3; i++)
				addWrench[i] = clamp(addWrench[i], -addForceCap, addForceCap);
			for (int i = 3; i < 6; i++)
				addWrench[i] = clamp(addWrench[i], -addTorqueCap, addTorqueCap);
		}
		else if (k.equals("freedrive_stiffness")) freedriveStiffness = clamp(x, 0, 300);
		else if (k.equals("freedrive_damping")) freedriveDamping = clamp(x, 0.1, 1.0);
		else if (k.equals("servo_min_time")) servoMinTime = clamp(x, 0.001, 1.0);
		else if (k.equals("twist_max_lead")) twistMaxLead = clamp(x, 1.0, 200.0);
		else if (k.equals("state_rate")) stateRateHz = (int) clamp(Math.round(x), 1, 500);
		else if (k.equals("cmd_port") || k.equals("state_port")) {
			int p = (int) Math.round(x);
			if (p < 30000 || p > 30010)
				return k + " must be 30000..30010 (ports Sunrise opens for applications)";
			if ((k.equals("cmd_port") && p == statePort) || (k.equals("state_port") && p == cmdPort))
				return "command and state port must differ";
			if (k.equals("cmd_port")) cmdPort = p;
			else statePort = p;
			if (!loadingSettings)
				getLogger().info("iiwa_ros2: " + k + " = " + p + " takes effect after restarting the application");
		}
		else return "unknown setting '" + k + "'";
		return null;
	}

	private IProcessData pd(String key) {
		try {
			return getApplicationData().getProcessData("r2_" + key);
		} catch (Exception e) {
			return null;
		}
	}

	/** initialize(): SmartPad process data -> fields. */
	private void loadSettingsFromPendant() {
		loadingSettings = true;
		int found = 0;
		for (int i = 0; i < SETTING_KEYS.length; i++) {
			String k = SETTING_KEYS[i];
			try {
				IProcessData p = pd(k);
				if (p == null || p.getValue() == null)
					continue;
				Object v = p.getValue();
				String err = applySetting(k, String.valueOf(v));
				if (err != null)
					getLogger().warn("iiwa_ros2: SmartPad setting " + k + ": " + err);
				pdLast.put(k, v);
				found++;
			} catch (Exception e) {
				getLogger().warn("iiwa_ros2: cannot read setting r2_" + k + ": " + e);
			}
		}
		loadingSettings = false;
		if (found == 0)
			getLogger().warn("iiwa_ros2: no r2_* process data found -> SmartPad settings disabled (check RoboticsAPI.data.xml)");
	}

	private static boolean sameValue(Object a, Object b) {
		if (a == null || b == null)
			return a == b;
		if (a instanceof Number && b instanceof Number) {
			double x = ((Number) a).doubleValue(), y = ((Number) b).doubleValue();
			return Math.abs(x - y) <= 1e-6 * Math.max(1.0, Math.abs(x));
		}
		return a.toString().trim().equalsIgnoreCase(b.toString().trim());
	}

	/**
	 * Two-way sync. A process data value that differs from what we last saw was
	 * edited on the SmartPad -> apply it. Otherwise, if the setting was changed
	 * from ROS, write it to the process data so the SmartPad shows it.
	 */
	private boolean pendantDev() {
		return System.currentTimeMillis() < pendantDevUntil;
	}

	/** Password typed into "ROS2 dev: Password" on the SmartPad -> 15 min developer mode. */
	private void checkPendantPassword() {
		try {
			IProcessData p = pd("dev_password");
			if (p == null || p.getValue() == null)
				return;
			String pw = String.valueOf(p.getValue()).trim();
			if (pw.length() == 0)
				return;
			p.setValue("");   // never leave the password visible
			if (DEV_PASSWORD_SHA256.equals(sha256(pw))) {
				pendantDevUntil = System.currentTimeMillis() + PENDANT_DEV_MS;
				getLogger().info("iiwa_ros2: SmartPad developer mode ON for 15 min (DEV key = off)");
			} else {
				getLogger().warn("iiwa_ros2: wrong developer password on the SmartPad");
			}
		} catch (Exception e) {
			// ignore
		}
	}

	private void syncPendant() {
		checkPendantPassword();
		for (int i = 0; i < SETTING_KEYS.length; i++) {
			String k = SETTING_KEYS[i];
			try {
				IProcessData p = pd(k);
				if (p == null)
					continue;
				Object pv = p.getValue();
				synchronized (lock) {
					Object last = pdLast.get(k);
					if (!sameValue(pv, last) && isProtectedSetting(k) && !pendantDev()) {
						getLogger().warn("iiwa_ros2: " + k + " is protected: enter the password in "
								+ "'ROS2 dev: Password' first (developer mode)");
						p.setValue((Serializable) getSetting(k));
						pdLast.put(k, p.getValue());
					} else if (!sameValue(pv, last)) {
						String err = applySetting(k, String.valueOf(pv));
						if (err != null) {
							getLogger().warn("iiwa_ros2: SmartPad change of " + k + " rejected: " + err);
							p.setValue((Serializable) getSetting(k));
						} else {
							getLogger().info("iiwa_ros2: " + k + " = " + pv + " (from SmartPad)");
						}
						pdLast.put(k, p.getValue());
					} else {
						Object cur = getSetting(k);
						if (!sameValue(cur, last)) {
							p.setValue((Serializable) cur);
							pdLast.put(k, p.getValue());
						}
					}
				}
			} catch (Exception e) {
				// one bad entry must not stop the others
			}
		}
	}

	// ==================================================================
	// SmartPad user keys (application keys only, no safety function)
	// ==================================================================

	private void createUserKeys() {
		try {
			// ---- bar 1: "ROS2" ----
			IUserKeyBar bar = getApplicationUI().createUserKeyBar("ROS2");
			keyFreedrive = bar.addUserKey(0, new IUserKeyListener() {
				public void onKeyEvent(IUserKey key, UserKeyEvent event) {
					if (event == UserKeyEvent.KeyDown)
						onFreedriveKey();
				}
			}, true);
			keyFreedrive.setText(UserKeyAlignment.TopMiddle, "FREE");
			keyFreedrive.setText(UserKeyAlignment.BottomMiddle, "DRIVE");

			keyStop = bar.addUserKey(1, new IUserKeyListener() {
				public void onKeyEvent(IUserKey key, UserKeyEvent event) {
					if (event == UserKeyEvent.KeyDown) {
						synchronized (lock) {
							stopAll();
						}
						getLogger().info("iiwa_ros2: STOP key (application stop, not an emergency stop)");
					}
				}
			}, true);
			keyStop.setText(UserKeyAlignment.TopMiddle, "STOP");
			keyStop.setText(UserKeyAlignment.BottomMiddle, "MOTION");

			keyOverride = bar.addDoubleUserKey(2, new IUserKeyListener() {
				public void onKeyEvent(IUserKey key, UserKeyEvent event) {
					double o = getApplicationControl().getApplicationOverride();
					if (event == UserKeyEvent.FirstKeyDown)
						o = Math.min(1.0, Math.round(o * 10.0 + 1.0) / 10.0);
					else if (event == UserKeyEvent.SecondKeyDown)
						o = Math.max(0.1, Math.round(o * 10.0 - 1.0) / 10.0);
					else
						return;
					getApplicationControl().setApplicationOverride(o);
					getLogger().info("iiwa_ros2: application override " + Math.round(o * 100) + " %");
				}
			}, true);
			keyOverride.setText(UserKeyAlignment.TopMiddle, "OVR +");
			keyOverride.setText(UserKeyAlignment.BottomMiddle, "OVR -");
			bar.publish();

			// ---- bar 2: "ROS2 force" ----
			IUserKeyBar bar2 = getApplicationUI().createUserKeyBar("ROS2 force");
			keyForceStop = bar2.addUserKey(0, new IUserKeyListener() {
				public void onKeyEvent(IUserKey key, UserKeyEvent event) {
					if (event != UserKeyEvent.KeyDown)
						return;
					synchronized (lock) {
						if (forceStopThreshold > 0.0) {
							savedForceStop = forceStopThreshold;
							forceStopThreshold = 0.0;
						} else {
							forceStopThreshold = savedForceStop > 0.0 ? savedForceStop : 40.0;
						}
					}
					getLogger().info("iiwa_ros2: force stop " + (forceStopThreshold > 0 ? forceStopThreshold + " N" : "OFF"));
				}
			}, true);
			keyForceStop.setText(UserKeyAlignment.TopMiddle, "F-STOP");

			keyLock = bar2.addUserKey(1, new IUserKeyListener() {
				public void onKeyEvent(IUserKey key, UserKeyEvent event) {
					if (event != UserKeyEvent.KeyDown)
						return;
					synchronized (lock) {
						rosLocked = !rosLocked;
						// locking takes the robot away from ROS: end ROS motions/streaming (freedrive stays)
						if (rosLocked && !"freedrive".equals(mode) && !"idle".equals(mode))
							stopAll();
					}
					getLogger().info("iiwa_ros2: ROS commands " + (rosLocked ? "LOCKED (read/stop only)" : "allowed"));
				}
			}, true);
			keyLock.setText(UserKeyAlignment.TopMiddle, "ROS");

			keyPosMode = bar2.addUserKey(2, new IUserKeyListener() {
				public void onKeyEvent(IUserKey key, UserKeyEvent event) {
					if (event != UserKeyEvent.KeyDown)
						return;
					String r = setControlMode(new String[] { "SET_CONTROL_MODE", "position" });
					if (r.startsWith("ERR"))
						getLogger().warn("iiwa_ros2: " + r);
					else
						getLogger().info("iiwa_ros2: control mode -> position (extra force cleared)");
				}
			}, true);
			keyPosMode.setText(UserKeyAlignment.TopMiddle, "POS");
			keyPosMode.setText(UserKeyAlignment.BottomMiddle, "MODE");

			keyInfo = bar2.addUserKey(3, new IUserKeyListener() {
				public void onKeyEvent(IUserKey key, UserKeyEvent event) {
					if (event == UserKeyEvent.KeyDown)
						getLogger().info("iiwa_ros2: " + config());
				}
			}, true);
			keyInfo.setText(UserKeyAlignment.TopMiddle, "INFO");
			bar2.publish();

			// ---- bar 3: "ROS2 dev" ----
			IUserKeyBar bar3 = getApplicationUI().createUserKeyBar("ROS2 dev");
			keyDev = bar3.addUserKey(0, new IUserKeyListener() {
				public void onKeyEvent(IUserKey key, UserKeyEvent event) {
					if (event != UserKeyEvent.KeyDown)
						return;
					if (pendantDev()) {
						pendantDevUntil = 0;
						getLogger().info("iiwa_ros2: SmartPad developer mode OFF");
					} else {
						getLogger().info("iiwa_ros2: developer mode: type the password into process data "
								+ "'ROS2 dev: Password'");
					}
				}
			}, true);
			keyDev.setText(UserKeyAlignment.TopMiddle, "DEV");
			keyProg = bar3.addUserKey(1, new IUserKeyListener() {
				public void onKeyEvent(IUserKey key, UserKeyEvent event) {
					if (event != UserKeyEvent.KeyDown)
						return;
					synchronized (lock) {
						if (progRunning) {
							stopAll();
							progResult = "stopped";
						}
					}
					getLogger().info("iiwa_ros2: program " + progResult + " (" + program.size() + " steps loaded)");
				}
			}, true);
			keyProg.setText(UserKeyAlignment.TopMiddle, "PROG");
			keyProg.setText(UserKeyAlignment.BottomMiddle, "STOP");
			bar3.publish();
		} catch (Exception e) {
			getLogger().warn("iiwa_ros2: SmartPad keys not available: " + e);
		}
	}

	private void onFreedriveKey() {
		String r;
		synchronized (lock) {
			if ("freedrive".equals(mode)) {
				stopAll();
				r = "OK";
				getLogger().info("iiwa_ros2: freedrive OFF");
			} else {
				r = freedriveStart(new String[] { "FREEDRIVE_START" });
				if (!r.startsWith("ERR"))
					getLogger().info("iiwa_ros2: freedrive ON (" + freedriveType + ")");
			}
		}
		if (r.startsWith("ERR"))
			getLogger().warn("iiwa_ros2: freedrive: " + r);
	}

	/** LEDs / texts of the keys and the "ROS2: Status" process data, only when something changed. */
	private void updateKeysAndStatus() {
		try {
			boolean free = "freedrive".equals(mode);
			boolean active = !"idle".equals(mode);
			double fs = forceStopThreshold;
			boolean dev = pendantDev();
			String sig = mode + "|" + fs + "|" + rosLocked + "|" + dev + "|" + progRunning;
			if (!sig.equals(keySignature) && keyFreedrive != null) {
				keySignature = sig;
				if (keyDev != null) {
					keyDev.setText(UserKeyAlignment.BottomMiddle, dev ? "ON" : "off");
					keyDev.setLED(UserKeyAlignment.BottomLeft, dev ? UserKeyLED.Yellow : UserKeyLED.Grey, UserKeyLEDSize.Small);
				}
				if (keyProg != null)
					keyProg.setLED(UserKeyAlignment.BottomLeft, progRunning ? UserKeyLED.Green : UserKeyLED.Grey, UserKeyLEDSize.Small);
				keyFreedrive.setLED(UserKeyAlignment.Middle, free ? UserKeyLED.Green : UserKeyLED.Grey, UserKeyLEDSize.Small);
				keyStop.setLED(UserKeyAlignment.Middle, active ? UserKeyLED.Yellow : UserKeyLED.Grey, UserKeyLEDSize.Small);
				keyForceStop.setText(UserKeyAlignment.BottomMiddle, fs > 0 ? Math.round(fs) + " N" : "OFF");
				keyForceStop.setLED(UserKeyAlignment.BottomLeft, fs > 0 ? UserKeyLED.Green : UserKeyLED.Grey, UserKeyLEDSize.Small);
				keyLock.setText(UserKeyAlignment.BottomMiddle, rosLocked ? "LOCKED" : "free");
				keyLock.setLED(UserKeyAlignment.BottomLeft, rosLocked ? UserKeyLED.Red : UserKeyLED.Green, UserKeyLEDSize.Small);
			}
			String prog = progRunning ? String.format(Locale.US, " | step %d/%d", progStep + 1, progSteps) : "";
			String status = String.format(Locale.US, "%s%s | ROS %s | %d client(s) %s | F-stop %s | %s%s",
					mode, prog, rosLocked ? "LOCKED" : "free", Integer.valueOf(clientCount), commandClient,
					fs > 0 ? Math.round(fs) + "N" : "off", controlModeName, dev ? " | DEV" : "");
			if (!status.equals(lastStatus)) {
				lastStatus = status;
				IProcessData p = pd("status");
				if (p != null)
					p.setValue(status);
			}
		} catch (Exception e) {
			// UI problems must never affect motion
		}
	}

	private static double[] args(String[] t, int n) {
		return args(t, 0, n);
	}

	/** Parse n numbers starting after token index 'skip' (0 = after the command). */
	private static double[] args(String[] t, int skip, int n) {
		if (t.length < 1 + skip + n)
			throw new IllegalArgumentException("expected " + n + " numbers after '" + t[0] + "'");
		double[] a = new double[n];
		for (int i = 0; i < n; i++) {
			a[i] = Double.parseDouble(t[1 + skip + i]);
			if (Double.isNaN(a[i]) || Double.isInfinite(a[i]))
				throw new IllegalArgumentException("invalid number " + t[1 + skip + i]);
		}
		return a;
	}

	private static double clamp(double v, double lo, double hi) {
		return v < lo ? lo : (v > hi ? hi : v);
	}

	private static void closeQuietly(Socket s) {
		if (s != null)
			try {
				s.close();
			} catch (IOException e) {
				// ignore
			}
	}

	private static void closeQuietly(ServerSocket s) {
		if (s != null)
			try {
				s.close();
			} catch (IOException e) {
				// ignore
			}
	}
}
