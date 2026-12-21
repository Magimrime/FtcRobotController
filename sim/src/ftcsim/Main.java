package ftcsim;

import java.io.IOException;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.nio.file.Path;
import java.nio.file.Paths;
import java.text.SimpleDateFormat;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.Date;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Locale;
import java.util.Map;
import java.util.concurrent.ExecutorService;
import java.util.concurrent.Executors;
import java.util.concurrent.Future;

/**
 * BIOBUZZ AUTO simulator.
 *   run    [key=value ...]               one match, detailed log + picture
 *   matrix [suite=all|auto4|auto5|auto6|auto10|auto3|pinpoint|stress|quick] [seeds=3] [threads=N] [key=value ...]
 * Results go to sim/results/.
 */
public class Main {

    // The FLOWERS for the Auto6 suites, as fixed objects "x,y,radius" on "our side". Jin, 2026-12-08: every wall
    // has one. Far wall: about 48 in. from our alliance wall (Auto3's note: the robot at X 60 touched it, at 62 not).
    // Our alliance wall: not known where along it, so both panel joints (Y 48 and 96). The near wall's is on the
    // other alliance's half. Sizes are a guess (7 in. across, reaching 7 in. into the field).
    static final String FLOWERS = "48,140.5,3.5;3.5,48,3.5;3.5,96,3.5";

    public static void main(String[] args) throws Exception {
        Locale.setDefault(Locale.US);
        if (args.length == 0 || args[0].equals("help") || args[0].equals("-h")) {
            usage();
            return;
        }
        String cmd = args[0];
        List<String> rest = new ArrayList<>(Arrays.asList(args).subList(1, args.length));
        Map<String, String> kv = Scenario.parse(rest);
        Path out = Paths.get(kv.containsKey("out") ? kv.remove("out") : "sim/results");
        if (cmd.equals("run")) {
            Scenario s = Scenario.of(kv);
            Runner.Result r = Runner.run(s);
            Path dir = out.resolve("single");
            Runner.write(r, dir);
            Path page = Viewer.write(java.util.Collections.singletonList(r), dir, s.name + ".html", s.name);
            System.out.println(s.name);
            System.out.println("  " + r.oneLine());
            for (World.Volley v : r.volleys) System.out.println("  " + v.describe());
            System.out.println("  files: " + dir.resolve(s.name + ".log") + " (.csv, .svg)");
            if (page != null) System.out.println("  replay: " + page.toAbsolutePath() + "  (double-click to open)");
            for (String e : r.events) {
                if (!e.contains("  doing: ")) System.out.println("    " + e);
            }
            System.exit(r.pass ? 0 : 1);
        } else if (cmd.equals("matrix")) {
            String suite = kv.containsKey("suite") ? kv.remove("suite") : "all";
            int seeds = Integer.parseInt(kv.containsKey("seeds") ? kv.remove("seeds") : "3");
            int threads = Integer.parseInt(kv.containsKey("threads") ? kv.remove("threads")
                    : String.valueOf(Math.max(1, Runtime.getRuntime().availableProcessors() - 1)));
            List<Map<String, String>> list = suite(suite, seeds);
            for (Map<String, String> m : list) m.putAll(kv);
            String stamp = new SimpleDateFormat("yyyyMMdd-HHmmss").format(new Date());
            Path dir = out.resolve(suite + "-" + stamp);
            matrix(list, dir, threads, suite, kv);
        } else {
            usage();
        }
    }

    static void usage() {
        System.out.println("BIOBUZZ AUTO simulator: runs the real TeamCode OpMode against a simulated robot and field.\n"
                + "  run    [key=value ...]        one match. e.g. run opmode=Auto4 alliance=blue start=far up=far noise=harsh seed=4\n"
                + "  matrix [suite=all|auto4|auto5|auto6|auto3|pinpoint|stress|quick] [seeds=3] [threads=N] [key=value ...]\n"
                + "Settings: see sim/README.md (any Scenario field, e.g. strafeEff=0.8 camDropRate=0.2 partnerTip=5).");
    }

    // ================================================================ suites

    static Map<String, String> sc(String... kv) {
        Map<String, String> m = new LinkedHashMap<>();
        for (int i = 0; i + 1 < kv.length; i += 2) m.put(kv[i], kv[i + 1]);
        return m;
    }

    static boolean hasOpMode(String op) {
        try {
            Class.forName("org.firstinspires.ftc.teamcode." + op, false, Main.class.getClassLoader());
            return true;
        } catch (ClassNotFoundException e) {
            return false;
        }
    }

    static List<Map<String, String>> suite(String name, int seeds) {
        List<Map<String, String>> out = new ArrayList<>();
        boolean all = name.equals("all");
        // Auto4 (Limelight), Auto5 (webcam) and Auto6 (Limelight + Pinpoint) share the picks and the brain,
        // so they get the same matches
        for (String op : new String[] {"Auto4", "Auto5", "Auto6"}) {
        boolean exact = name.equals(op.toLowerCase(Locale.US));
        if (!exact && !hasOpMode(op)) continue;
        boolean mine = all || exact;
        if (mine || name.equals("quick")) {
            for (String alliance : new String[] {"red", "blue"}) {
                for (String start : new String[] {"near", "far"}) {
                    for (String up : new String[] {"near", "far"}) {
                        out.add(sc("opmode", op, "alliance", alliance, "start", start, "up", up, "noise", "none", "seed", "1"));
                        if (name.equals("quick")) {
                            out.add(sc("opmode", op, "alliance", alliance, "start", start, "up", up, "noise", "typical", "seed", "1"));
                            continue;
                        }
                        for (String noise : new String[] {"typical", "harsh"}) {
                            for (int seed = 1; seed <= seeds; seed++) {
                                out.add(sc("opmode", op, "alliance", alliance, "start", start, "up", up, "noise", noise, "seed", String.valueOf(seed)));
                            }
                        }
                    }
                }
            }
        }
        if (mine || name.equals("stress")) {
            // the driver's X pick (right and wrong), no noise: the logic alone
            out.add(sc("opmode", op, "noise", "none", "up", "near", "pick", "near", "name", op + "-pick-near-right"));
            out.add(sc("opmode", op, "noise", "none", "up", "far", "pick", "far", "name", op + "-pick-far-right"));
            out.add(sc("opmode", op, "noise", "none", "up", "near", "pick", "far", "name", op + "-pick-far-WRONG"));
            out.add(sc("opmode", op, "noise", "none", "up", "far", "pick", "near", "name", op + "-pick-near-WRONG"));
        }
        if (mine || name.equals("stress")) {
            // ONE problem at a time on a perfect robot (red, near start, near CELL up), so each row shows what that problem does
            String[][] stress = {
                    {"no-camera", "camera", "false"},
                    {"camera-no-pictures", "camNoFrames", "true"},
                    {"camera-dropouts", "camDropRate", "0.5", "camDropLen", "1.5"},
                    {"camera-misreads", "camMisread", "0.15"},
                    {"camera-pitch-5deg-off", "camPitch", "20"},
                    {"camera-height-2in-off", "camHeight", "10"},
                    {"upfar-tags-tilt", "up", "far"},
                    {"upfar-tags-dont-tilt", "up", "far", "tagTilt", "0"},
                    {"partner-tips-before-first-look", "partnerTip", "0"},
                    {"partner-tips-before-first-look-tags-dont-tilt", "partnerTip", "0", "tagTilt", "0"},
                    {"partner-tips-at-12s", "partnerTip", "12"},
                    {"needs-5-balls-to-tip", "tipBalls", "5"},
                    {"knock-at-8s", "bumpAt", "8", "bumpX", "4", "bumpY", "3", "bumpH", "10"},
                    {"start-2deg-crooked", "startErrH", "2"},
                    {"start-3in-4deg-off", "startErrX", "3", "startErrH", "4"},
                    {"low-battery", "batteryV0", "11.4", "batteryR", "0.1"},
                    {"strafe-eff-0.84", "strafeEff", "0.84"},
                    {"wheel-slip", "kSlip", "0.4", "aMaxF", "170", "aMaxS", "120", "alphaMax", "14"},
                    {"imu-drift-0.1deg-per-s", "imuBias", "0.1"},
                    {"imu-freezes-at-6s", "imuFreezeAt", "6"},
                    {"dead-encoder-FR", "deadEncoder", "1"},
                    {"slow-siphon-2s-per-turn", "siphonSecPerTurn", "2.0"},
                    {"biobuzz-config", "config", "TeamCode/hardware-config/biobuzz.xml"},
            };
            for (String[] st : stress) {
                if ("biobuzz-config".equals(st[0]) && !Files.exists(Paths.get(st[2]))) continue;
                Map<String, String> m = sc("opmode", op, "noise", "none", "seed", "1", "name", op + "-stress-" + st[0]);
                for (int i = 1; i + 1 < st.length; i += 2) m.put(st[i], st[i + 1]);
                out.add(m);
            }
        }
        if (op.equals("Auto6") && (mine || name.equals("stress") || name.equals("pinpoint"))) {
            // Auto6's goBILDA Pinpoint going wrong, and the Limelight without 3D: each on two setups, typical noise
            String[][] pin = {
                    {"no-pinpoint", "pinpoint", "false"},
                    {"pod-x-backward", "podFlipX", "true"},
                    {"pod-y-backward", "podFlipY", "true"},
                    {"pod-x-dead", "podDeadX", "true"},
                    {"pod-y-dead", "podDeadY", "true"},
                    {"pod-offsets-unmeasured", "podXOff", "-90", "podYOff", "-120"},
                    {"wrong-pod-kind-long", "podScale", "0.667"},
                    {"wrong-pod-kind-short", "podScale", "1.5"},
                    {"pinpoint-out-8s-to-11s", "pinFailAt", "8", "pinFailLen", "3"},
                    {"pinpoint-dies-at-8s", "pinFailAt", "8"},
                    {"pinpoint-one-bad-reading", "pinJumpAt", "10"},
                    {"pinpoint-imu-drift-0.1deg-per-s", "pinImuDrift", "0.1"},
                    {"limelight-3d-off", "cam3d", "false"},
            };
            String[][] setups = {{"red", "near", "near"}, {"blue", "far", "far"}};
            for (String[] st : pin) {
                for (String[] su : setups) {
                    // "presses a": the driver picks the Pinpoint with CROSS in INIT (Auto6 starts on the wheel encoders)
                    Map<String, String> m = sc("opmode", op, "alliance", su[0], "start", su[1], "up", su[2], "noise", "typical", "seed", "1",
                            "presses", "a", "name", op + "-pin-" + st[0] + "-" + su[0] + "-" + su[1] + "-up" + su[2]);
                    for (int i = 1; i + 1 < st.length; i += 2) m.put(st[i], st[i + 1]);
                    out.add(m);
                }
            }
        }
        if (name.equals("brutal") || name.equals(op.toLowerCase(Locale.US) + "-brutal")) {
            // much more noise than "harsh", motors that change strength mid-match, random knocks, other robots in the way
            for (String alliance : new String[] {"red", "blue"}) {
                for (String start : new String[] {"near", "far"}) {
                    for (String up : new String[] {"near", "far"}) {
                        for (int seed = 1; seed <= seeds; seed++) {
                            out.add(sc("opmode", op, "alliance", alliance, "start", start, "up", up, "noise", "brutal", "seed", String.valueOf(seed)));
                        }
                    }
                }
            }
        }
        if (name.equals("interference") || name.equals(op.toLowerCase(Locale.US) + "-interference")) {
            // ONE kind of interference at a time on an otherwise perfect robot, both start spots
            String[][] cases = {
                    {"motor-strength-wanders-5pct", "gainWalk", "0.05"},
                    {"motor-strength-wobbles-10pct", "gainWobble", "0.10", "gainWobbleHz", "0.8"},
                    {"FL-weakens-to-70pct-at-6s", "gainStepWheel", "0", "gainStepAt", "6", "gainStepTo", "0.7"},
                    {"FR-weakens-to-70pct-at-6s", "gainStepWheel", "1", "gainStepAt", "6", "gainStepTo", "0.7"},
                    {"BL-weakens-to-70pct-at-6s", "gainStepWheel", "2", "gainStepAt", "6", "gainStepTo", "0.7"},
                    {"BR-weakens-to-70pct-at-6s", "gainStepWheel", "3", "gainStepAt", "6", "gainStepTo", "0.7"},
                    {"FL-weakens-to-50pct-at-12s", "gainStepWheel", "0", "gainStepAt", "12", "gainStepTo", "0.5"},
                    {"BR-weakens-to-50pct-at-12s", "gainStepWheel", "3", "gainStepAt", "12", "gainStepTo", "0.5"},
                    {"knocks-0.3-per-s", "knockRate", "0.3"},
                    {"knocks-0.3-per-s-big", "knockRate", "0.3", "knockIn", "6", "knockDeg", "15"},
                    {"1-robot-wandering", "robots", "1"},
                    {"3-robots-wandering", "robots", "3"},
                    {"object-by-the-GARDEN", "blockers", "30,14,7"},
                    {"object-in-the-middle-of-our-side", "blockers", "30,45,9"},
                    {"object-near-the-leg", "blockers", "40,60,8"},
            };
            for (String start : new String[] {"near", "far"}) {
                for (String[] c : cases) {
                    for (int seed = 1; seed <= (c[0].contains("robot") || c[0].contains("knock") || c[0].contains("wanders") ? seeds : 1); seed++) {
                        Map<String, String> m = sc("opmode", op, "start", start, "up", start, "noise", "none", "seed", String.valueOf(seed),
                                "name", op + "-int-" + start + "-" + c[0] + "-s" + seed);
                        for (int i = 1; i + 1 < c.length; i += 2) m.put(c[i], c[i + 1]);
                        out.add(m);
                    }
                }
            }
        }
        if (name.equals("chaos") || name.equals(op.toLowerCase(Locale.US) + "-chaos")) {
            // every seed is a different random mix of base noise and kinds of trouble (see Scenario, noise=chaos);
            // alliance, start spot and which CELL is up cycle with the seed. seeds=200 means 200 different matches
            for (int seed = 1; seed <= seeds; seed++) {
                out.add(sc("opmode", op, "alliance", seed % 2 == 0 ? "blue" : "red", "start", (seed / 2) % 2 == 0 ? "near" : "far",
                        "up", (seed / 4) % 2 == 0 ? "near" : "far", "noise", "chaos", "seed", String.valueOf(seed)));
            }
        }
        if (name.equals("interference2") || name.equals(op.toLowerCase(Locale.US) + "-interference2")) {
            // the new kinds of trouble, ONE at a time on an otherwise perfect robot, both start spots
            String[][] cases = {
                    {"defender-arrives-at-6s", "defenders", "1", "defenderFrom", "6"},
                    {"defender-arrives-at-0s", "defenders", "1", "defenderFrom", "0"},
                    {"2-defenders", "defenders", "2", "defenderFrom", "4"},
                    {"robot-crosses-our-wall-corridor-8s", "movers", "22,20,22,110,8,14,11"},
                    {"robot-crosses-our-wall-corridor-14s", "movers", "22,110,22,20,14,20,11"},
                    {"robot-parks-in-the-corridor-from-3s", "movers", "70,70,22,70,0,3,11"},
                    {"robot-parks-by-the-shooting-spot-near", "movers", "40,20,40,22,0,1,11"},
                    {"robot-parks-by-the-shooting-spot-far", "movers", "40,124,40,122,0,1,11"},
                    {"robot-in-the-GARDEN-corner", "blockers", "22,16,9"},
                    {"hive-3in-toward-our-wall", "hiveOffX", "-3"},
                    {"hive-3in-toward-the-midline", "hiveOffX", "3"},
                    {"hive-3in-toward-the-near-wall", "hiveOffY", "-3"},
                    {"hive-3in-toward-the-far-wall", "hiveOffY", "3"},
                    {"hive-5in-diagonal", "hiveOffX", "-5", "hiveOffY", "5"},
                    {"slippery-corridor", "slick", "10,25,45,120,0.4"},
                    {"slippery-start-area", "slick", "40,0,72,40,0.4"},
                    {"slippery-everywhere", "slick", "0,0,72,144,0.5"},
                    {"brownout-at-5s", "brownoutAt", "5", "brownoutDrop", "3", "brownoutLen", "0.5"},
                    {"brownout-at-15s", "brownoutAt", "15", "brownoutDrop", "3", "brownoutLen", "0.5"},
                    {"imu-jumps-20deg-at-6s", "imuSpikeAt", "6", "imuSpikeDeg", "20"},
                    {"imu-jumps-minus-20deg-at-12s", "imuSpikeAt", "12", "imuSpikeDeg", "-20"},
                    {"camera-knocked-8deg-down-at-8s", "camStepAt", "8", "camPitchStep", "-8"},
                    {"camera-knocked-8deg-up-at-8s", "camStepAt", "8", "camPitchStep", "8"},
                    {"camera-knocked-5deg-sideways-at-14s", "camStepAt", "14", "camYawStep", "5"},
                    {"lights-flicker-3s-from-3s", "lightDipAt", "3", "lightDipLen", "3", "lightDipP", "0.1"},
                    {"lights-flicker-6s-from-10s", "lightDipAt", "10", "lightDipLen", "6", "lightDipP", "0.2"},
                    {"left-side-stronger-10pct-per-10s", "gainSkew", "0.1"},
                    {"right-side-stronger-10pct-per-10s", "gainSkew", "-0.1"},
                    {"two-wheels-weaken", "gainStepWheel", "0", "gainStepAt", "5", "gainStepTo", "0.6", "gainStep2Wheel", "3", "gainStep2At", "9", "gainStep2To", "0.6"},
                    {"a-wheel-dies-at-8s", "gainStepWheel", "1", "gainStepAt", "8", "gainStepTo", "0.0"},
                    {"start-10in-off-toward-the-midline", "startErrX", "10"},
                    {"start-10in-off-toward-the-wall", "startErrX", "-10"},
                    {"start-15deg-crooked", "startErrH", "15"},
                    {"start-minus-15deg-crooked", "startErrH", "-15"},
            };
            for (String start : new String[] {"near", "far"}) {
                for (String alliance : new String[] {"red", "blue"}) {
                    for (String[] c : cases) {
                        Map<String, String> m = sc("opmode", op, "alliance", alliance, "start", start, "up", start, "noise", "none", "seed", "1",
                                "name", op + "-int2-" + alliance + "-" + start + "-" + c[0]);
                        for (int i = 1; i + 1 < c.length; i += 2) m.put(c[i], c[i + 1]);
                        out.add(m);
                    }
                }
            }
        }
        if (name.equals("positions") || name.equals(op.toLowerCase(Locale.US) + "-positions")) {
            // where the robot really is at the start: both alliances, both start spots, both CELL states, the driver
            // placing it off along the wall (X) and crooked (heading), the other HIVE either way; perfect robot otherwise
            for (String alliance : new String[] {"red", "blue"}) {
                for (String start : new String[] {"near", "far"}) {
                    for (String up : new String[] {"near", "far"}) {
                        for (int errX : new int[] {-6, -3, 0, 3, 6}) {
                            for (int errH : new int[] {-5, 0, 5}) {
                                out.add(sc("opmode", op, "alliance", alliance, "start", start, "up", up, "noise", "none", "seed", "1",
                                        "startErrX", String.valueOf(errX), "startErrH", String.valueOf(errH),
                                        "name", op + "-pos-" + alliance + "-" + start + "-up" + up + "-x" + errX + "-h" + errH));
                            }
                        }
                        for (String theirs : new String[] {"audience", "scoring"}) {
                            out.add(sc("opmode", op, "alliance", alliance, "start", start, "up", up, "noise", "none", "seed", "1",
                                    "theirUp", theirs, "name", op + "-pos-" + alliance + "-" + start + "-up" + up + "-theirs-" + theirs));
                        }
                    }
                }
            }
        }
        if (name.equals(op.toLowerCase(Locale.US) + "-explore")) {
            // every start case x driver pick x noise, plus one problem at a time on every start case (camera / right pick, no noise);
            // names: <op>-x-<situation>-<alliance>-<start>-up<up>-pick<pick>-<noise>-s<seed> (the replay page's pickers read them)
            String[][] sits = {
                    {"normal"},
                    {"notip1", "noTip", "1"},
                    {"nevertip", "noTip", "1,2,3,4"},
                    {"miss2", "missBalls", "1,2"},
                    {"intake2", "missPickups", "1,2"},
                    {"partner0", "partnerTip", "0"},
                    {"partner12", "partnerTip", "12"},
                    {"nocam", "camera", "false"},
                    {"nopin", "pinpoint", "false"},
                    {"pinpick", "presses", "a"},  // the driver picks the Pinpoint with CROSS (the default is the wheel encoders)
            };
            for (String[] sit : sits) {
                boolean normal = sit[0].equals("normal");
                for (String alliance : new String[] {"red", "blue"}) {
                    for (String start : new String[] {"near", "far"}) {
                        for (String up : new String[] {"near", "far"}) {
                            for (String pick : new String[] {"camera", "near", "far"}) {
                                if (!normal && !pick.equals("camera") && !pick.equals(up)) continue;  // problems: camera and the right pick only
                                List<String[]> noises = new ArrayList<>();
                                noises.add(new String[] {"none", "1"});
                                if (normal || sit[0].equals("pinpick")) {
                                    for (String nz : new String[] {"typical", "harsh"}) {
                                        for (int seed = 1; seed <= 3; seed++) noises.add(new String[] {nz, String.valueOf(seed)});
                                    }
                                }
                                for (String[] nz : noises) {
                                    Map<String, String> m = sc("opmode", op, "alliance", alliance, "start", start, "up", up, "pick", pick,
                                            "noise", nz[0], "seed", nz[1], "initTime", "5", "blockers", FLOWERS,
                                            "name", op + "-x-" + sit[0] + "-" + alliance + "-" + start + "-up" + up + "-pick" + pick + "-" + nz[0] + "-s" + nz[1]);
                                    for (int i = 1; i + 1 < sit.length; i += 2) m.put(sit[i], sit[i + 1]);
                                    out.add(m);
                                }
                            }
                        }
                    }
                }
            }
        }
        if (name.equals(op.toLowerCase(Locale.US) + "-routes")) {
            // every start case with every driver pick, perfect robot: the planned route of each case
            for (String alliance : new String[] {"red", "blue"}) {
                for (String start : new String[] {"near", "far"}) {
                    for (String up : new String[] {"near", "far"}) {
                        for (String pick : new String[] {"camera", "near", "far"}) {
                            out.add(sc("opmode", op, "alliance", alliance, "start", start, "up", up, "pick", pick, "noise", "none", "seed", "1",
                                    "blockers", FLOWERS, "name", op + "-route-" + alliance + "-" + start + "-up" + up + "-pick" + pick));
                        }
                    }
                }
            }
            // an alliance partner tips our HIVE: the route changes
            out.add(sc("opmode", op, "noise", "none", "seed", "1", "partnerTip", "0", "name", op + "-stress-partner-tips-before-first-look"));
            out.add(sc("opmode", op, "noise", "none", "seed", "1", "partnerTip", "12", "name", op + "-stress-partner-tips-at-12s"));
            out.add(sc("opmode", op, "noise", "none", "seed", "1", "start", "far", "up", "far", "partnerTip", "12", "name", op + "-stress-far-start-partner-tips-at-12s"));
        }
        if (mine || name.equals("misses") || name.equals(op.toLowerCase(Locale.US) + "-routes")) {
            // balls that don't go in, and a HIVE that doesn't tip; perfect robot otherwise (red)
            String[][] cases = {
                    {"near-2-of-4-miss-in-volley-1", "missBalls", "1,2"},
                    {"near-all-4-miss-in-volley-1", "missBalls", "1,2,3,4"},
                    {"near-2-of-4-miss-in-volley-2", "missBalls", "5,6"},
                    {"near-hive-does-not-tip-volley-1", "noTip", "1"},
                    {"near-hive-does-not-tip-volley-2", "noTip", "2"},
                    {"near-hive-never-tips", "noTip", "1,2,3,4"},
                    {"near-hive-does-not-tip-volley-1-no-camera", "noTip", "1", "camera", "false"},
                    {"near-hive-does-not-tip-volley-1-tags-dont-tilt", "noTip", "1", "tagTilt", "0"},
                    {"near-2-of-4-miss-in-volley-1-no-camera", "missBalls", "1,2", "camera", "false"},
                    {"far-hive-does-not-tip-volley-1", "start", "far", "up", "far", "noTip", "1"},
                    {"far-2-of-4-miss-in-volley-1", "start", "far", "up", "far", "missBalls", "1,2"},
                    {"far-hive-does-not-tip-volley-1-no-camera", "start", "far", "up", "far", "noTip", "1", "camera", "false"},
                    // the intake fails to pick up GARDEN POLLEN (ball 1 = nearest our alliance wall)
                    {"near-intake-misses-1-GARDEN-ball", "missPickups", "1"},
                    {"near-intake-misses-2-GARDEN-balls", "missPickups", "1,2"},
                    {"near-intake-misses-all-GARDEN-balls", "missPickups", "1,2,3,4"},
                    {"near-only-2-balls-in-GARDEN", "gardenCount", "2"},
                    {"near-GARDEN-empty", "gardenCount", "0"},
                    {"near-intake-misses-1-and-1-bounces-out", "missPickups", "1", "missBalls", "5"},
                    {"far-intake-misses-2-GARDEN-balls", "start", "far", "up", "far", "missPickups", "1,2"},
            };
            for (String[] c : cases) {
                Map<String, String> m = sc("opmode", op, "noise", "none", "seed", "1", "name", op + "-misses-" + c[0]);
                for (int i = 1; i + 1 < c.length; i += 2) m.put(c[i], c[i + 1]);
                out.add(m);
            }
            for (int seed = 1; seed <= seeds; seed++) {
                out.add(sc("opmode", op, "noise", "none", "intakeMiss", "0.25", "seed", String.valueOf(seed),
                        "name", op + "-misses-random-25pct-intake-misses-s" + seed));
            }
            for (String rate : new String[] {"0.3", "0.5"}) {
                for (int seed = 1; seed <= seeds; seed++) {
                    out.add(sc("opmode", op, "noise", "none", "shotMiss", rate, "seed", String.valueOf(seed),
                            "name", op + "-misses-random-" + Math.round(Double.parseDouble(rate) * 100) + "pct-bounce-out-s" + seed));
                }
            }
        }
        }  // for each OpMode
        if (name.equals("auto8") && hasOpMode("Auto8")) {
            // Auto8 (Jin, 2026-12-12): red, audience wall only: shoot 4, wait 10 s, under the HIVE, left into the LOADING ZONE.
            // Pinpoint (its default), wheel encoders (CROSS) and the round-the-HIVE route (SQUARE), every noise; then one
            // problem at a time on a perfect robot.
            String op8 = "Auto8";
            for (String pos : new String[] {"pinpoint", "wheels", "round"}) {
                List<String[]> noises = new ArrayList<>();
                noises.add(new String[] {"none", "1"});
                for (String nz : new String[] {"typical", "harsh"}) {
                    for (int seed = 1; seed <= seeds; seed++) noises.add(new String[] {nz, String.valueOf(seed)});
                }
                for (String[] nz : noises) {
                    out.add(sc("opmode", op8, "noise", nz[0], "seed", nz[1], "blockers", FLOWERS, "presses", pos.equals("wheels") ? "a" : pos.equals("round") ? "x" : "",
                            "name", op8 + "-" + pos + "-" + nz[0] + "-s" + nz[1]));
                }
            }
            String[][] cases = {
                    {"hive-does-not-tip", "noTip", "1"},
                    {"start-3in-toward-the-midline", "startErrX", "3"},
                    {"start-3in-toward-our-wall", "startErrX", "-3"},
                    {"start-4deg-crooked", "startErrH", "4"},
                    {"start-minus-4deg-crooked", "startErrH", "-4"},
                    {"hive-3in-toward-our-wall", "hiveOffX", "-3"},
                    {"hive-3in-toward-the-midline", "hiveOffX", "3"},
                    {"hive-3in-toward-the-far-wall", "hiveOffY", "3"},
                    {"strafe-eff-0.84", "strafeEff", "0.84"},
                    {"wheel-slip", "kSlip", "0.4", "aMaxF", "170", "aMaxS", "120", "alphaMax", "14"},
                    {"imu-drift-0.1deg-per-s", "imuBias", "0.1"},
                    {"low-battery", "batteryV0", "11.4", "batteryR", "0.1"},
                    {"no-pinpoint", "pinpoint", "false"},
                    {"pod-y-backward", "podFlipY", "true"},
                    {"pinpoint-dies-at-15s", "pinFailAt", "15"},
                    // something in the way under the HIVE (a CELL hanging low, a robot): it backs out and goes round
                    {"blocked-under-the-hive", "blockers", FLOWERS + ";60,72,5"},
                    {"robot-parks-under-the-hive-at-10s", "movers", "60,40,60,60,8,10,8"},
                    {"robot-parked-in-the-lane-past-the-hive", "blockers", FLOWERS + ";34,114,9"},
                    {"robot-in-the-loading-zone", "blockers", FLOWERS + ";10,104,8"},
            };
            for (String[] c : cases) {
                Map<String, String> m = sc("opmode", op8, "noise", "none", "seed", "1", "blockers", FLOWERS, "name", op8 + "-" + c[0]);
                for (int i = 1; i + 1 < c.length; i += 2) m.put(c[i], c[i + 1]);
                out.add(m);
            }
        }
        if ((all && hasOpMode("Auto3")) || name.equals("auto3")) {
            for (String alliance : new String[] {"red", "blue"}) {
                for (String up : new String[] {"near", "far"}) {
                    for (String path : new String[] {"green", "red"}) {
                        out.add(sc("opmode", "Auto3", "alliance", alliance, "up", up, "path", path, "noise", "none", "seed", "1"));
                        for (int seed = 1; seed <= seeds; seed++) {
                            out.add(sc("opmode", "Auto3", "alliance", alliance, "up", up, "path", path, "noise", "typical", "seed", String.valueOf(seed)));
                        }
                    }
                }
            }
        }
        if (name.equals("auto10") && hasOpMode("Auto10")) {
            // Auto10 (Jin, 2026-12-12): Auto7 that goes on from the GARDEN to the OTHER wall to shoot, then parks.
            // Every start case with the driver's SQUARE pick right (pick = the CELL really up), on the Pinpoint (its
            // default) and on the wheel encoders (CROSS), every noise; then one problem at a time on a perfect robot.
            String op10 = "Auto10";
            for (String pos : new String[] {"pinpoint", "wheels"}) {
                for (String alliance : new String[] {"red", "blue"}) {
                    for (String start : new String[] {"near", "far"}) {
                        for (String up : new String[] {"near", "far"}) {
                            List<String[]> noises = new ArrayList<>();
                            noises.add(new String[] {"none", "1"});
                            for (String nz : new String[] {"typical", "harsh"}) {
                                for (int seed = 1; seed <= seeds; seed++) noises.add(new String[] {nz, String.valueOf(seed)});
                            }
                            for (String[] nz : noises) {
                                out.add(sc("opmode", op10, "alliance", alliance, "start", start, "up", up, "pick", up, "noise", nz[0], "seed", nz[1],
                                        "blockers", FLOWERS, "presses", pos.equals("wheels") ? "a" : "",
                                        "name", op10 + "-" + pos + "-" + alliance + "-" + start + "-up" + up + "-" + nz[0] + "-s" + nz[1]));
                            }
                        }
                    }
                }
            }
            String[][] cases = {
                    {"hive-does-not-tip", "noTip", "1"},
                    {"needs-5-balls-to-tip", "tipBalls", "5"},
                    {"square-not-pressed-far-cell-up", "up", "far", "pick", "camera"},
                    {"start-3in-toward-the-midline", "startErrX", "3"},
                    {"start-4deg-crooked", "startErrH", "4"},
                    {"start-minus-4deg-crooked", "startErrH", "-4"},
                    {"hive-3in-toward-our-wall", "hiveOffX", "-3"},
                    {"hive-3in-toward-the-far-wall", "hiveOffY", "3"},
                    {"strafe-eff-0.84", "strafeEff", "0.84"},
                    {"wheel-slip", "kSlip", "0.4", "aMaxF", "170", "aMaxS", "120", "alphaMax", "14"},
                    {"imu-drift-0.1deg-per-s", "imuBias", "0.1"},
                    {"low-battery", "batteryV0", "11.4", "batteryR", "0.1"},
                    {"slow-siphon-2s-per-turn", "siphonSecPerTurn", "2.0"},
                    {"no-pinpoint", "pinpoint", "false"},
                    {"pod-y-backward", "podFlipY", "true"},
                    {"pinpoint-out-12s-to-14s", "pinFailAt", "12", "pinFailLen", "2"},
                    {"pinpoint-dies-at-12s", "pinFailAt", "12"},
                    {"pinpoint-one-bad-reading", "pinJumpAt", "13"},
                    {"pod-offsets-off-by-20mm", "podXOff", "99", "podYOff", "-156"},
                    {"robot-parked-in-the-lane-along-our-wall", "blockers", FLOWERS + ";27,66,9"},
                    {"robot-in-the-loading-zone", "blockers", FLOWERS + ";10,104,8"},
            };
            for (String[] c : cases) {
                Map<String, String> m = sc("opmode", op10, "noise", "none", "seed", "1", "pick", "near", "blockers", FLOWERS, "name", op10 + "-" + c[0]);
                for (int i = 1; i + 1 < c.length; i += 2) m.put(c[i], c[i + 1]);
                out.add(m);
            }
        }
        if (out.isEmpty()) throw new IllegalArgumentException("unknown suite " + name);
        return out;
    }

    // ================================================================ matrix + report

    static void matrix(List<Map<String, String>> list, Path dir, int threads, String suite, Map<String, String> common) throws Exception {
        Path runs = dir.resolve("runs");
        Files.createDirectories(runs);
        System.out.println("Running " + list.size() + " matches on " + threads + " threads -> " + dir);
        ExecutorService pool = Executors.newFixedThreadPool(threads);
        List<Runner.Result> results = new ArrayList<>();
        try {
            List<Future<Runner.Result>> futures = new ArrayList<>();
            for (Map<String, String> m : list) {
                futures.add(pool.submit(() -> {
                    Runner.Result r = Runner.run(Scenario.of(m));
                    Runner.write(r, runs);
                    return r;
                }));
            }
            for (Future<Runner.Result> f : futures) {
                Runner.Result r = f.get();
                results.add(r);
                System.out.printf(Locale.US, "  %-48s %s%n", r.s.name, r.oneLine());
            }
            pool.shutdown();
        } finally {
            pool.shutdownNow();
        }
        report(results, dir, suite, common);
        Path page = Viewer.write(results, dir, "viewer.html", suite + " · " + dir.getFileName());
        if (page != null) System.out.println("Replay: " + page.toAbsolutePath() + "  (double-click to open in a browser)");
    }

    /** Groups runs that differ only by seed. */
    static String group(Runner.Result r) {
        String n = r.s.name;
        return n.replaceAll("-s\\d+$", "");
    }

    static void report(List<Runner.Result> results, Path dir, String suite, Map<String, String> common) throws IOException {
        List<String> md = new ArrayList<>();
        int pass = 0;
        for (Runner.Result r : results) if (r.pass) pass++;
        md.add("# BIOBUZZ AUTO simulator: " + suite);
        md.add("");
        md.add(String.format(Locale.US, "%d matches, **%d PASS, %d FAIL**. %s", results.size(), pass, results.size() - pass,
                common.isEmpty() ? "" : "Settings for every run: " + common));
        md.add("");
        md.add("PASS = no crash, no midline crossing (G402), no HIVE leg contact, no volley at a DOWN CELL, and at least one TIP. "
                + "Points = 20 per TIP + LEAVE 3 + PARK 5 (the LOADING ZONE is a guess).");
        md.add("");
        md.add("## By scenario");
        md.add("");
        md.add("| Scenario | runs | pass | points (min / avg / max) | TIPS avg | LEAVE | PARK | odometry error max (in.) | closest to midline / HIVE leg (in.) | why it failed |");
        md.add("|---|---|---|---|---|---|---|---|---|---|");
        Map<String, List<Runner.Result>> groups = new LinkedHashMap<>();
        for (Runner.Result r : results) groups.computeIfAbsent(group(r), k -> new ArrayList<>()).add(r);
        for (Map.Entry<String, List<Runner.Result>> g : groups.entrySet()) {
            List<Runner.Result> rs = g.getValue();
            int p = 0, lv = 0, pk = 0, min = 999, max = -1;
            double sum = 0, tips = 0, err = 0, mid = 1e9, leg = 1e9;
            Map<String, Integer> why = new LinkedHashMap<>();
            for (Runner.Result r : rs) {
                mid = Math.min(mid, r.midClearMin);
                leg = Math.min(leg, r.legClearMin);
                if (r.pass) p++;
                if (r.leave) lv++;
                if (r.park) pk++;
                min = Math.min(min, r.points);
                max = Math.max(max, r.points);
                sum += r.points;
                tips += r.tips;
                err = Math.max(err, r.odoErrMax);
                for (String reason : r.failReasons) {
                    String key = reason.replaceAll(",? ?up to [0-9.]+ in\\.", "").replaceAll(" \\(\\d+ times?, [0-9.]+ in\\. deep\\)", "")
                            .replaceAll("^\\d+ volley\\(s\\)", "volley").replaceAll("\\|.*", "").trim();
                    if (key.length() > 90) key = key.substring(0, 90) + "...";
                    why.merge(key, 1, Integer::sum);
                }
            }
            StringBuilder w = new StringBuilder();
            for (Map.Entry<String, Integer> e : why.entrySet()) {
                w.append(w.length() > 0 ? "; " : "").append(e.getKey()).append(rs.size() > 1 ? " (" + e.getValue() + ")" : "");
            }
            md.add(String.format(Locale.US, "| %s | %d | %s | %d / %.0f / %d | %.1f | %d/%d | %d/%d | %.1f | %s / %s | %s |", g.getKey(), rs.size(),
                    p == rs.size() ? "**" + p + "**" : String.valueOf(p), min, sum / rs.size(), max, tips / rs.size(), lv, rs.size(), pk, rs.size(), err,
                    mid > 1e8 ? "-" : String.format(Locale.US, "%.1f", mid), leg > 1e8 ? "-" : String.format(Locale.US, "%.1f", leg),
                    w.toString().replace("|", "/")));
        }
        md.add("");
        md.add("## Every run");
        md.add("");
        md.add("| Run | result | points | TIPS at (s) | volleys | done at (s) | end pose X, Y, heading | odometry error max | notes |");
        md.add("|---|---|---|---|---|---|---|---|---|");
        for (Runner.Result r : results) {
            md.add(String.format(Locale.US, "| [%s](runs/%s.svg) ([log](runs/%s.log)) | %s | %d | %s | %d | %s | %.0f, %.0f, %.0f | %.1f | %s |",
                    r.s.name, r.s.name, r.s.name, r.verdict(), r.points, r.tipTimes.isEmpty() ? "-" : r.tipTimes, r.volleyCount,
                    r.doneAt < 0 ? "busy" : String.format(Locale.US, "%.1f", r.doneAt),
                    r.endPose == null ? 0 : r.endPose[0], r.endPose == null ? 0 : r.endPose[1], r.endPose == null ? 0 : r.endPose[2],
                    r.odoErrMax, (r.pass ? String.join("; ", r.notes) : String.join("; ", r.failReasons)).replace("|", "/")));
        }
        Files.write(dir.resolve("summary.md"), md, StandardCharsets.UTF_8);

        List<String> csv = new ArrayList<>();
        csv.add("name,opmode,alliance,start,up,pick,noise,seed,result,points,tips,tip_times,leave,park,volleys,down_volleys,midline_fouls,leg_hits,done_at,odo_err_max,odo_err_mean,odo_err_end,end_x,end_y,end_h,leg_clear,obj_hits,knocks,ingredients,reasons");
        for (Runner.Result r : results) {
            Scenario s = r.s;
            csv.add(String.format(Locale.US, "%s,%s,%s,%s,%s,%s,%s,%d,%s,%d,%d,\"%s\",%b,%b,%d,%d,%d,%d,%.1f,%.2f,%.2f,%.2f,%.1f,%.1f,%.0f,%.1f,%d,%d,%s,\"%s\"",
                    s.name, s.opmode, s.alliance, s.start, s.up, s.pick, s.noise, s.seed, r.verdict(), r.points, r.tips, r.tipTimes,
                    r.leave, r.park, r.volleyCount, r.downVolleys, r.midlineFouls, r.legHits, r.doneAt, r.odoErrMax, r.odoErrMean, r.odoErrEnd,
                    r.endPose == null ? 0 : r.endPose[0], r.endPose == null ? 0 : r.endPose[1], r.endPose == null ? 0 : r.endPose[2],
                    Math.min(99, r.legClearMin), r.objHits, r.knocks, s.ingredients().replace(" ", "+"),
                    String.join("; ", r.pass ? r.notes : r.failReasons).replace("\"", "'")));
        }
        Files.write(dir.resolve("summary.csv"), csv, StandardCharsets.UTF_8);
        System.out.printf(Locale.US, "%n%d matches: %d PASS, %d FAIL.  Report: %s%n", results.size(), pass, results.size() - pass, dir.resolve("summary.md"));
    }
}
