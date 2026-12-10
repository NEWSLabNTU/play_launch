//! rlm's conformance suite at the tag this repository pins
//! (contract-semantics.md 5.2, stage F6): a change to what a contract means
//! reaches play_launch as a failing case here, not as code that compiles and
//! means something else.

#[test]
fn rlm_conformance_suite_holds_at_the_pinned_tag() {
    let n = ros_launch_manifest_check::conformance::run_all().unwrap_or_else(|e| panic!("{e}"));
    assert!(n > 0, "no conformance case found at the pinned tag");
}
