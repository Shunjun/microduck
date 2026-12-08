//! Thin access to robotd's shared servo-debug session; never opens the motor port.
use super::*;
use clap::ValueEnum;
use serde_json::{Value, json};

#[derive(Debug, Clone, Copy, ValueEnum)]
pub(super) enum Mode {
    Off,
    Hold,
}
impl Mode {
    fn name(self) -> &'static str {
        match self {
            Self::Off => "off",
            Self::Hold => "hold",
        }
    }
}
#[derive(Debug, Subcommand)]
pub(super) enum DebugCommand {
    /// Read the shared session without entering it.
    Status {
        #[arg(long)]
        json: bool,
    },
    /// Enter exclusive debug and unload. Support the robot first.
    Enter {
        #[arg(long)]
        yes: bool,
        #[arg(long)]
        json: bool,
    },
    /// Exit and unload; retain saved commissioning progress without persisting EEPROM.
    Exit {
        #[arg(long)]
        yes: bool,
        #[arg(long)]
        json: bool,
    },
    /// Read all servo feedback in the current debug session.
    Scan {
        #[arg(long)]
        json: bool,
    },
    /// Select off/hold using the global hardware gain settings.
    Mode {
        mode: Mode,
        #[arg(long)]
        yes: bool,
        #[arg(long)]
        json: bool,
    },
    /// Start a NEW temporary midpoint calibration; resets all current draft progress.
    Prepare {
        #[arg(long)]
        yes: bool,
        #[arg(long)]
        json: bool,
    },
    /// Start/resume zero-offset adjustment without writing offset registers.
    ZeroPrepare {
        #[arg(long)]
        yes: bool,
        #[arg(long)]
        json: bool,
    },
    /// Preview one candidate offset as an absolute servo target.
    ZeroPreview {
        #[arg(long)]
        id: u8,
        #[arg(long, allow_hyphen_values = true)]
        offset: i32,
        #[arg(long)]
        yes: bool,
        #[arg(long)]
        json: bool,
    },
    /// Stage candidate offsets in RAM and the host checkpoint; preserve hold/off states.
    ZeroSave {
        #[arg(long)]
        yes: bool,
        #[arg(long)]
        json: bool,
    },
    /// Capture the standard reference pose in the temporary draft.
    Capture {
        #[arg(long)]
        yes: bool,
        #[arg(long)]
        json: bool,
    },
    /// Validate and commit the complete calibration, leaving motors unloaded.
    Finish {
        #[arg(long)]
        yes: bool,
        #[arg(long)]
        json: bool,
    },
    /// Send an advanced servo-debug JSON object (joint calibration, output limit, IMU, etc.).
    Request {
        #[arg(value_parser=parse_request)]
        params: Value,
        #[arg(long)]
        yes: bool,
        #[arg(long)]
        json: bool,
    },
}
fn parse_request(text: &str) -> Result<Value, String> {
    if text.len() > 16 * 1024 {
        return Err("debug request exceeds 16 KiB".into());
    }
    let value: Value = serde_json::from_str(text).map_err(|e| e.to_string())?;
    if !value.is_object() || value["op"].as_str().is_none_or(str::is_empty) {
        return Err("expected a JSON object with an op string".into());
    }
    Ok(value)
}
impl DebugCommand {
    fn args(self) -> Result<(Value, bool), Failure> {
        let (params, yes, json) = match self {
            Self::Status { json } => return Ok((json!({"op":"status"}), json)),
            Self::Scan { json } => return Ok((json!({"op":"scan"}), json)),
            Self::Enter { yes, json } => (json!({"op":"enter"}), yes, json),
            Self::Exit { yes, json } => (json!({"op":"exit"}), yes, json),
            Self::Mode { mode, yes, json } => {
                let v = json!({"op":"mode", "mode":mode.name()});
                (v, yes, json)
            }
            Self::Prepare { yes, json } => (json!({"op":"reference_prepare"}), yes, json),
            Self::ZeroPrepare { yes, json } => (json!({"op":"zero_offsets_prepare"}), yes, json),
            Self::ZeroPreview {
                id,
                offset,
                yes,
                json,
            } => (
                json!({"op":"zero_offset_preview", "id":id, "offset":offset}),
                yes,
                json,
            ),
            Self::ZeroSave { yes, json } => (json!({"op":"zero_offsets_save"}), yes, json),
            Self::Capture { yes, json } => (json!({"op":"reference_capture"}), yes, json),
            Self::Finish { yes, json } => (json!({"op":"finish"}), yes, json),
            Self::Request { params, yes, json } => (params, yes, json),
        };
        if !yes {
            return Err(Failure::new(exit::USAGE, "debug changes may unload or power joints; support the robot and re-run with --yes. Saved commissioning progress is retained across Exit.".into()));
        }
        Ok((params, json))
    }
}
fn ask(client: &mut Client, params: Value) -> Result<Value, Failure> {
    result_of(client.call(&proto::Call::RobotServoDebug(params))?)
}
pub(super) fn run(socket: &Path, command: DebugCommand) -> Result<(), Failure> {
    // Consent/JSON validation happens before opening any daemon connection.
    let (params, json_output) = command.args()?;
    let mut client = Client::connect_to("robotd", socket)?;
    client.hello()?;
    let result = ask(&mut client, params.clone())?;
    let active = result["active"].as_bool().ok_or_else(|| {
        Failure::new(
            exit::FAILED,
            "robotd returned no debug session status".into(),
        )
    })?;
    if params["op"] == "exit" && active {
        return Err(Failure::new(
            exit::REFUSED,
            "robotd still reports an active debug session".into(),
        ));
    }
    if json_output {
        println!("{}", compact(&result));
    } else {
        println!(
            "debug session: {}",
            if active { "active" } else { "inactive" }
        );
        println!(
            "mode: {} · P: {}",
            result["mode"].as_str().unwrap_or("unknown"),
            result["p"]
        );
        if let Some(rows) = result["readings"].as_array() {
            println!(
                "servos: {}/{} responding",
                rows.iter()
                    .filter(|r| r["ticks"].is_number() && r["error"].is_null())
                    .count(),
                proto::JOINT_IDS.len()
            );
        }
        if let Some(error) = result["error"].as_str() {
            println!("feedback: {error}");
        }
        if params["op"] == "exit" {
            println!(
                "session closed; joints unloaded; staged calibration retained; EEPROM unchanged"
            );
        }
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn destructive_requests_require_consent_before_connecting() {
        assert!(matches!(
            DebugCommand::Exit {
                yes: false,
                json: false
            }
            .args(),
            Err(Failure {
                code: exit::USAGE,
                ..
            })
        ));
        assert_eq!(
            DebugCommand::Exit {
                yes: true,
                json: false
            }
            .args()
            .unwrap()
            .0,
            json!({"op":"exit"})
        );
        assert_eq!(
            DebugCommand::Mode {
                mode: Mode::Off,
                yes: true,
                json: false
            }
            .args()
            .unwrap()
            .0,
            json!({"op":"mode","mode":"off"})
        );
        assert_eq!(
            DebugCommand::Mode {
                mode: Mode::Hold,
                yes: true,
                json: false
            }
            .args()
            .unwrap()
            .0,
            json!({"op":"mode","mode":"hold"})
        );
    }
    #[test]
    fn advanced_requests_keep_signed_positions_and_reject_invalid_objects() {
        assert_eq!(
            parse_request(r#"{"op":"position","id":31,"ticks":-24}"#).unwrap()["ticks"],
            -24
        );
        for text in ["[]", "{}", r#"{"op":42}"#, "not-json"] {
            assert!(parse_request(text).is_err());
        }
    }
    #[test]
    fn mode_uses_global_config_and_exit_sends_real_exit_request() {
        use std::os::unix::net::UnixListener;
        for exit_session in [false, true] {
            let dir = tempfile::tempdir().unwrap();
            let path = dir.path().join("robot.sock");
            let listener = UnixListener::bind(&path).unwrap();
            let worker = std::thread::spawn(move || {
                let (mut stream, _) = listener.accept().unwrap();
                stream
                    .set_read_timeout(Some(Duration::from_secs(3)))
                    .unwrap();
                let mut reader = BufReader::new(stream.try_clone().unwrap());
                let mut requests = Vec::new();
                for n in 0..2 {
                    let mut line = String::new();
                    reader.read_line(&mut line).unwrap();
                    let request: Value = serde_json::from_str(&line).unwrap();
                    let result = if n == 0 {
                        json!({"api_version":proto::API_VERSION,"daemon_version":null,"revision":null})
                    } else {
                        json!({"active":!exit_session,"mode":"off","p":37,"readings":[],"error":null})
                    };
                    writeln!(
                        stream,
                        "{}",
                        json!({"jsonrpc":"2.0","id":request["id"],"result":result})
                    )
                    .unwrap();
                    requests.push(request);
                }
                requests
            });
            let command = if exit_session {
                DebugCommand::Exit {
                    yes: true,
                    json: true,
                }
            } else {
                DebugCommand::Mode {
                    mode: Mode::Hold,
                    yes: true,
                    json: true,
                }
            };
            run(&path, command).unwrap();
            let requests = worker.join().unwrap();
            let last = requests.last().unwrap();
            assert_eq!(last["method"], "robot.servoDebug");
            assert_eq!(
                last["params"]["op"],
                if exit_session { "exit" } else { "mode" }
            );
            if !exit_session {
                assert!(last["params"].get("p").is_none());
                assert_eq!(last["params"]["mode"], "hold");
            }
        }
    }
}
