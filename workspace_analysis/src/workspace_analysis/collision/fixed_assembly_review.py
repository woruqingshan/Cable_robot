"""Revalidate only previously reviewed rigid assemblies. No frequency permissions."""
from hashlib import sha256
import json
from pathlib import Path
from .geometry_audit import topology
from .semantic import SemanticConfig,parse_srdf
from .errors import CollisionError

DEFAULT_CONFIG=Path(__file__).resolve().parents[3]/"config/collision/r3c_fixed_assembly.json"


def fixed_assembly_semantic(model,config_path=DEFAULT_CONFIG):
    cfg=json.loads(Path(config_path).read_text())
    sources={Path(p).name:h for p,h in model.source_hashes.items()}
    if sources!=cfg["vendor_xacro_sha256"]:
        raise CollisionError("R3-C vendor source fingerprint mismatch")
    xml=cfg["srdf_xml"]
    pairs=parse_srdf(xml,model)["disabled_pairs"]
    expected=sorted(cfg["reviewed_pairs"])
    if pairs!=expected:raise CollisionError("R3-C fixed subset mismatch")
    entries=[]
    for pair in pairs:
        path=topology(model,*pair)
        if not path["joint_path"] or path["moving_joints"]:
            raise CollisionError("Moving/unknown pair cannot be a fixed assembly exemption")
        entries.append(dict(links=pair,decision="disabled_model_only",
            evidence="Prior c3 semantic manifest + current matching vendor inputs + fixed joint path + fresh Native contact/relative-transform audit",
            joint_path=path["joint_path"],scope="fixed rigid assembly internal overlap only; physical assembly unverified"))
    review=dict(id="r3c_fixed_assembly_subset",status="model_only_partial",hardware_validated=False,
        urdf_sha256=model.metadata()["expanded_urdf_sha256"],srdf_sha256=sha256(xml.encode()).hexdigest(),
        disabled_pairs=pairs,pair_reviews=entries,source_config_sha256=sha256(Path(config_path).read_bytes()).hexdigest(),
        evidence_status="COLLISION_MODEL_REVIEWED_fixed_subset_only",
        unresolved_moving_pairs="REMAIN_CHECKED",environment_exemptions=[])
    return SemanticConfig.from_xml(xml,model,review)
