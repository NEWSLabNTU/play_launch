//! The CPU partition helper (#59, W3): what it does, and what it refuses.

use play_launch_tests::{fixtures, process::ManagedProcess};
use std::{
    collections::BTreeMap,
    io::{BufRead, BufReader, Write},
    os::unix::{fs::PermissionsExt, process::CommandExt},
    path::{Path, PathBuf},
    process::{Child, ChildStdin, ChildStdout, Command, Stdio},
    time::{Duration, Instant},
};

struct Helper {
    child: Child,
    to: Option<ChildStdin>,
    from: BufReader<ChildStdout>,
}

impl Helper {
    fn start(path: &Path) -> Self {
        Self::spawn(Command::new(path))
    }

    fn spawn(mut command: Command) -> Self {
        let mut child = command
            .stdin(Stdio::piped())
            .stdout(Stdio::piped())
            .spawn()
            .unwrap();
        Self {
            to: child.stdin.take(),
            from: BufReader::new(child.stdout.take().unwrap()),
            child,
        }
    }

    /// The answer; empty when the helper has ended.
    fn ask(&mut self, request: &str) -> String {
        let to = self.to.as_mut().unwrap();
        let _ = to.write_all(format!("{request}\n").as_bytes());
        let mut answer = String::new();
        let _ = self.from.read_line(&mut answer);
        answer.trim_end().to_string()
    }

    fn create(&mut self, cpu: u32) -> PathBuf {
        let answer = self.ask(&format!("create {cpu}"));
        let name = answer
            .strip_prefix("ok ")
            .unwrap_or_else(|| panic!("{answer}"));
        Path::new("/sys/fs/cgroup").join(name)
    }
}

impl Drop for Helper {
    fn drop(&mut self) {
        drop(self.to.take());
        let _ = self.child.wait();
    }
}

struct Sleeper(Child);
impl Drop for Sleeper {
    fn drop(&mut self) {
        let _ = self.0.kill();
        let _ = self.0.wait();
    }
}

/// The CPUs this machine lends out, highest first: other tests pin their nodes
/// to the lowest ones.
fn spare_cpu(nth: usize) -> u32 {
    let text = std::fs::read_to_string("/sys/fs/cgroup/cpuset.cpus.effective").unwrap();
    let mut cpus: Vec<u32> = text
        .trim()
        .split(',')
        .flat_map(|p| {
            let (a, b) = p.split_once('-').unwrap_or((p, p));
            a.parse().unwrap()..=b.parse().unwrap()
        })
        .collect();
    cpus.reverse();
    cpus[nth]
}

fn allowed(pid: &str) -> String {
    std::fs::read_to_string(format!("/proc/{pid}/status"))
        .unwrap_or_default()
        .lines()
        .find_map(|l| l.strip_prefix("Cpus_allowed_list:"))
        .unwrap_or_default()
        .trim()
        .to_string()
}

fn can_run_on(cpu: u32) -> bool {
    Command::new("taskset")
        .args(["-c", &cpu.to_string(), "true"])
        .stderr(Stdio::null())
        .status()
        .unwrap()
        .success()
}

fn until(what: &str, done: impl Fn() -> bool) {
    let start = Instant::now();
    while !done() {
        assert!(
            start.elapsed() < Duration::from_secs(30),
            "{what}: never happened"
        );
        std::thread::sleep(Duration::from_millis(100));
    }
}

/// Without its capability it does nothing, whatever it is asked. A copy has
/// none, except for root, which CI runs as: then it is run as another user.
#[test]
fn without_the_capability_nothing_is_made() {
    let dir = tempfile::TempDir::new().unwrap();
    let copy = dir.path().join("helper");
    std::fs::copy(fixtures::partition_helper_bin(), &copy).unwrap();
    std::fs::set_permissions(dir.path(), std::fs::Permissions::from_mode(0o755)).unwrap();
    let command = || {
        let mut command = Command::new(&copy);
        // SAFETY: geteuid(2) takes nothing and cannot fail.
        if unsafe { libc::geteuid() } == 0 {
            command.uid(65534).gid(65534);
        }
        command
    };
    for request in ["create 0", "create ../x"] {
        let mut helper = Helper::spawn(command());
        assert_eq!(helper.ask(request), "error no capability");
        assert_eq!(helper.ask(request), "", "it goes on after a refusal");
    }
    let out = command()
        .args(["join", "0", "echo", "ran"])
        .output()
        .unwrap();
    assert_eq!((out.status.code(), out.stdout.len()), (Some(126), 0));
}

fn join(n: &str, program: &[&str]) -> std::process::Output {
    Command::new(fixtures::partition_helper_bin())
        .args(["join", n])
        .args(program)
        .output()
        .unwrap()
}

#[test]
fn only_free_cpus_and_only_itself() {
    if let Some(why) = fixtures::no_cpu_partition() {
        eprintln!("SKIP: only_free_cpus_and_only_itself: {why}");
        return;
    }
    let bin = fixtures::partition_helper_bin();
    let cpu = spare_cpu(0);
    for bad in [
        "create ../../etc".to_string(),
        "create /etc/passwd".to_string(),
        format!("create {cpu}/.."),
        "create 8191".to_string(),
        "add 1".to_string(),
        format!("create {}", "1,".repeat(5000)),
    ] {
        let answer = Helper::start(&bin).ask(&bad);
        assert!(answer.starts_with("error "), "{bad:.40}: {answer}");
    }

    assert!(can_run_on(cpu));
    let mut helper = Helper::start(&bin);
    let dir = helper.create(cpu);
    assert!(!can_run_on(cpu), "another program still gets CPU {cpu}");
    let name = dir.file_name().unwrap().to_str().unwrap().to_string();
    let n = name.rsplit_once('-').unwrap().1.to_string();

    // Not a partition of this user's: nothing runs.
    for other in ["15", "16", "-1", "../0", "0/..", ""] {
        let out = join(other, &["echo", "ran"]);
        assert_eq!(out.status.code(), Some(126), "join {other:?}: {out:?}");
        assert!(out.stdout.is_empty());
    }

    // What runs there is the user's own program, with nothing of the helper's.
    let script = "cat /proc/self/cgroup /proc/self/status; ls -l /proc/self/fd";
    let out = join(&n, &["sh", "-c", script]);
    let seen = String::from_utf8(out.stdout).unwrap();
    assert!(seen.contains(&format!("0::/{name}\n")), "{seen}");
    assert!(
        seen.contains(&format!("Cpus_allowed_list:\t{cpu}\n")),
        "{seen}"
    );
    for set in ["CapInh", "CapPrm", "CapEff", "CapAmb"] {
        assert!(
            seen.contains(&format!("{set}:\t0000000000000000\n")),
            "{seen}"
        );
    }
    assert!(!seen.contains("/sys/fs/cgroup"), "{seen}");

    // The group is this user's, so they can ask the kernel for more CPUs. It
    // must not leave the others without any.
    let everything = std::fs::read_to_string("/sys/devices/system/cpu/online").unwrap();
    let _ = std::fs::write(dir.join("cpuset.cpus"), &everything);
    let left = std::fs::read_to_string("/sys/fs/cgroup/cpuset.cpus.effective").unwrap();
    assert!(!left.trim().is_empty(), "no CPU is left for other programs");
    assert!(Command::new("true").status().unwrap().success());
    std::fs::write(dir.join("cpuset.cpus"), cpu.to_string()).unwrap();
    let state = std::fs::read_to_string(dir.join("cpuset.cpus.partition")).unwrap();
    if state.trim() != "root" {
        // The kernel gave the partition up instead: then nothing starts in it.
        assert_eq!(join(&n, &["true"]).status.code(), Some(126), "{state}");
        std::fs::write(dir.join("cpuset.cpus.partition"), "root").unwrap();
    }

    let mut child = Command::new(&bin)
        .args(["join", &n, "sleep", "60"])
        .spawn()
        .map(Sleeper)
        .unwrap();
    let pid = child.0.id().to_string();
    let members = || std::fs::read_to_string(dir.join("cgroup.procs")).unwrap();
    until("the program in the group", || members().trim() == pid);
    let taken = Helper::start(&bin).ask(&format!("create {cpu}"));
    assert!(taken.contains("offline or taken"), "{taken}");

    // A killed helper leaves the group. Its name is given while something
    // runs in it, and the next helper clears it once it is empty.
    helper.child.kill().unwrap();
    helper.child.wait().unwrap();
    assert!(dir.exists());
    let left = Helper::start(&bin).ask(&format!("create {cpu}"));
    assert!(left.contains(&name), "{left}");
    child.0.kill().unwrap();
    child.0.wait().unwrap();
    until("the group empty", || members().is_empty());
    let mut next = Helper::start(&bin);
    let again = next.create(cpu);
    drop(next);
    assert!(!again.exists());
    assert!(can_run_on(cpu));
}

/// The planned node runs in the partition, the other one is kept off its CPU,
/// and the CPU comes back when play_launch ends. Started through the helper, a
/// node has the environment of one started directly, and is still observed.
#[test]
fn a_launch_keeps_its_real_time_cpu_to_itself() {
    let blocked = fixtures::no_cpu_partition()
        .or_else(|| (!fixtures::host_can_apply_rt_sched()).then(|| "needs `just setcap`".into()));
    if let Some(why) = blocked {
        eprintln!("SKIP: a_launch_keeps_its_real_time_cpu_to_itself: {why}");
        return;
    }
    let env = fixtures::install_env();
    let work = tempfile::TempDir::new().unwrap();
    let cpu = spare_cpu(1);
    let sched = work.path().join("bringup.system.posix.yaml");
    std::fs::write(
        &sched,
        format!(
            "target: posix\npriority_assignment: manual\noverrides:\n  \
             talker: {{ sched_class: SCHED_FIFO, priority: 20, core: {cpu} }}\n"
        ),
    )
    .unwrap();
    let config = work.path().join("config.yaml");
    std::fs::write(&config, "interception: { enabled: true, events: true }\n").unwrap();
    let interceptor = "libplay_launch_interception.so";
    let so = fixtures::repo_root()
        .join("src/play_launch_interception/target/release")
        .join(interceptor);
    let mut cmd = fixtures::play_launch_cmd(&env);
    cmd.current_dir(work.path())
        .env("PLAY_LAUNCH_INTERCEPTION_SO", so)
        // Two more that the loader keeps from a program with a capability.
        .env("TMPDIR", work.path())
        .env("MALLOC_ARENA_MAX", "3")
        .args(["launch", "--disable-web-ui", "--sched-apply", "strict"])
        .arg("--config")
        .arg(&config)
        .arg("--sched")
        .arg(&sched)
        .arg(fixtures::test_workspace_path("simple_test").join("launch/pure_nodes.launch.xml"))
        .stdout(Stdio::null())
        .stderr(Stdio::null());
    let proc = ManagedProcess::spawn(&mut cmd).expect("spawn play_launch");
    let pid_of = |node: &str| {
        let file = work.path().join(format!("play_log/latest/node/{node}/pid"));
        std::fs::read_to_string(file)
            .unwrap_or_default()
            .trim()
            .to_string()
    };
    until("both nodes", || {
        !pid_of("listener").is_empty() && allowed(&pid_of("talker")) == cpu.to_string()
    });
    let group = std::fs::read_to_string(format!("/proc/{}/cgroup", pid_of("talker"))).unwrap();
    let name = group.trim().strip_prefix("0::/").unwrap().to_string();
    assert!(name.starts_with("play_launch-"), "{group}");
    assert!(!can_run_on(cpu));
    let environment = |node: &str| -> BTreeMap<String, String> {
        let text = std::fs::read(format!("/proc/{}/environ", pid_of(node))).unwrap();
        String::from_utf8_lossy(&text)
            .split('\0')
            .filter_map(|v| v.split_once('='))
            // Each process has its own descriptors.
            .filter(|(name, _)| !name.starts_with("PLAY_LAUNCH_"))
            .map(|(name, value)| (name.to_string(), value.to_string()))
            .collect()
    };
    let (mut joined, mut direct) = (environment("talker"), environment("listener"));
    for name in ["LD_LIBRARY_PATH", "TMPDIR", "MALLOC_ARENA_MAX"] {
        assert!(direct.contains_key(name), "{name}: {direct:?}");
    }
    // A real-time node may have the memory lock's library as well.
    let preloads = [&mut joined, &mut direct].map(|e| e.remove("LD_PRELOAD").unwrap_or_default());
    assert!(preloads[0].starts_with(&preloads[1]), "{preloads:?}");
    assert!(preloads[1].contains(interceptor), "{preloads:?}");
    assert_eq!(joined, direct);
    let listener = std::fs::read_to_string(format!("/proc/{}/cgroup", pid_of("listener"))).unwrap();
    assert!(!listener.contains(&name), "{listener}");

    std::thread::sleep(Duration::from_secs(3));
    drop(proc);
    let events = work
        .path()
        .join("play_log/latest/interception/events.jsonl");
    let events = std::fs::read_to_string(events).unwrap();
    assert!(
        events
            .lines()
            .any(|l| l.contains(r#""n":"/pure_test/talker""#) && l.contains(r#""d":"pub""#)),
        "the node in the partition was not observed:\n{events:.2000}"
    );
    until("the CPU given back", || {
        !Path::new("/sys/fs/cgroup").join(&name).exists() && can_run_on(cpu)
    });
}
