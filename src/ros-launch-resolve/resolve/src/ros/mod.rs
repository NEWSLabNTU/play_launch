//! The resolve pipeline over a parsed launch tree.
//!
//! Only the modules that need NO live ROS graph live here. `ament_index`,
//! `graph_builder`, `container_readiness`, `parameter_proxy` and the parameter
//! conversion helpers stayed in `play_launch` — they talk to a running system,
//! which is layer 3's job (RFC-0060).
pub mod acknowledge;
pub mod budget_book;
pub mod callback_ranks;
pub mod causal_dag_global;
pub mod causal_graph;
pub mod composable_processes;
pub mod contract_values;
pub mod contract_vs_code;
pub mod dds_env;
pub mod discovery_against;
pub mod extensions;
pub mod graph_identity;
pub mod hazard_sentence;
pub mod host_cores;
pub mod host_partition;
pub mod host_premises;
pub mod host_terms;
pub(crate) mod independence;
pub mod intra_process;
pub mod launch_dump;
pub mod link_samples;
pub mod manifest_graph;
pub mod manifest_loader;
pub mod middleware_env;
pub mod model_builder;
pub mod param_check;
pub mod period_range;
pub mod premises;
pub(crate) mod publish_age;
pub(crate) mod recovery;
pub mod rlm_lock;
pub(crate) mod safety_function;
pub mod sched_derive;
pub mod sched_loader;
pub mod sched_place;
pub mod sched_rta;
pub mod sched_search;
pub mod server_below_client;
pub mod shm_inversion;
pub mod silence_margins;
pub mod supervision;
pub mod value_rules;
pub mod visibility;
