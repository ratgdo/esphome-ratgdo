from pathlib import Path
import re
import sys


def toggle_env(mode, ref="softserial-killer"):
    if mode not in ["local", "remote"]:
        print("Usage: python toggle_env.py [local|remote] [branch_name]")
        sys.exit(1)

    yaml_files = [*Path().glob("*.yaml"), *Path("static").glob("*.yaml")]

    for filepath in yaml_files:
        if str(filepath) in {"secrets.yaml", "ratgdo.yaml"}:
            continue

        content = filepath.read_text(encoding="utf-8")

        # A YAML saved before ratgdo_ref does not define it
        source_ref = "${ratgdo_ref}" if "\n  ratgdo_ref:" in content else ref
        new_content = content
        # 1. Handle board files with `packages:` block
        if "packages:" in new_content:
            # Extract the base file name (e.g. base.yaml, base_secplusv1.yaml)
            base_file_match = re.search(
                r"file[s]?:\s*\[?(base[\w\.]*\.yaml)\]?", new_content
            )
            if base_file_match:
                base_file = base_file_match.group(1)

                # Create the standardized replacement blocks
                if mode == "local":
                    packages_block = f"""packages:
  # remote_package:
  #   url: https://github.com/ratgdo/esphome-ratgdo.git
  #   ref: {source_ref}
  #   files: [{base_file}]
  #   refresh: 1s
  remote_package: !include
    file: {base_file}"""
                else:
                    packages_block = f"""packages:
  remote_package:
    url: https://github.com/ratgdo/esphome-ratgdo.git
    ref: {source_ref}
    files: [{base_file}]
    refresh: 1s
  # remote_package: !include
  #   file: {base_file}"""

                # Replace everything from `packages:` to the next top-level key or EOF
                new_content = re.sub(
                    r"^packages:\n(?:^[ \t]+.*\n?|^\s*\n)*",
                    packages_block + "\n\n",
                    new_content,
                    flags=re.MULTILINE,
                )

        # 2. Handle base files with `external_components:` block
        if "external_components:" in new_content:
            if mode == "local":
                ext_block = f"""external_components:
  # - source:
  #     type: git
  #     url: https://github.com/ratgdo/esphome-ratgdo
  #     ref: {source_ref}
  #   refresh: 1s
  - source:
      type: local
      path: components"""
            else:
                ext_block = f"""external_components:
  - source:
      type: git
      url: https://github.com/ratgdo/esphome-ratgdo
      ref: {source_ref}
    refresh: 1s
  # - source:
  #     type: local
  #     path: components"""

            new_content = re.sub(
                r"^external_components:\n(?:^[ \t]+.*\n?|^\s*\n)*",
                ext_block + "\n\n",
                new_content,
                flags=re.MULTILINE,
            )
        # 3. The branch both blocks take their files from
        new_content = re.sub(
            r"^  ratgdo_ref: .*$",
            f"  ratgdo_ref: {ref}",
            new_content,
            flags=re.MULTILINE,
        )
        # 4. Handle dashboard_import branch suffix update
        new_content = re.sub(
            r"package_import_url: github://ratgdo/esphome-ratgdo/([^@\n]+)(?:@[^\n]+)?",
            f"package_import_url: github://ratgdo/esphome-ratgdo/\\1@{ref}",
            new_content,
        )

        if content != new_content:
            filepath.write_text(new_content, encoding="utf-8")
            print(f"Updated {filepath} to {mode} mode (ref: {ref})")


if __name__ == "__main__":
    if len(sys.argv) < 2:
        print("Usage: python toggle_env.py [local|remote] [branch_name]")
        sys.exit(1)

    toggle_env(sys.argv[1], sys.argv[2] if len(sys.argv) > 2 else "main")
