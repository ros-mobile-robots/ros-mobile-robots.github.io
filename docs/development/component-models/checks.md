# Component Model Checks

[Component Models](index.md) shows how a generator turns solid shapes into meshes for a robot's URDF. A wheel can reach the wrong height even when all three file formats agree. A correct wheel can also lose a face during export or go missing from an installed package.

Use the [unit tests](#unit-tests) to check dimensions and failure cases, [regeneration](#regenerate-meshes) to find stale files, [mesh checks](#mesh-checks) to inspect the exported triangles and [ROS builds](#ros-builds) to check the installed package. The checks run without a robot. They cannot establish [ground contact on DiffBot](index.md#centred-tread-above-the-footprint).

## The CI jobs

The package's [continuous integration workflow]({{ component_models_src_url }}/.github/workflows/ci.yml) runs on pull requests, pushes to [`main`]({{ component_models_src_url }}/.github/workflows/ci.yml#L7-L11) and manual requests. The jobs can run independently. The sections follow the workflow file, with the steps of each job in execution order. Each job uses a checkout of the package. For a local run on your PC, use [Run CI's checks locally]({{ component_models_src_url }}/CONTRIBUTING.md#run-cis-checks-locally).

## Regenerate meshes

The [job]({{ component_models_src_url }}/.github/workflows/ci.yml#L17-L40) installs Python, the system libraries and the [pinned generator packages]({{ component_models_src_url }}/generators/requirements.txt) in a specific Ubuntu 24.04 image. Use the [same environment]({{ component_models_src_url }}/README.md#regenerating-the-meshes) when investigating a byte difference. The system libraries can affect the result.

Trace both runs to the same checkout. Each [`--check` run]({{ component_models_src_url }}/generators/__main__.py#L173-L189) builds all parts outside [`meshes/`]({{ component_models_src_url }}/generators/__main__.py#L41-L43). The [`--keep` option]({{ component_models_src_url }}/generators/__main__.py#L226-L232) saves each run's meshes and companion files in a separate directory for inspection. The generator compares the new manifest text in memory.

<div role="img" aria-label="Two fresh generations compared with the checkout" markdown="block">

```mermaid
graph TD
  A["First run"] --> C["Compare with<br/>checkout"]
  B["Second run"] --> C
  C --> D["Same files<br/>and manifest"]
```

</div>

The [workflow]({{ component_models_src_url }}/.github/workflows/ci.yml#L28-L40) runs both comparisons before generating the optional millimetre files.

```yaml title="ci.yml" linenums="28"
--8<-- "{{ component_models_src_raw }}/.github/workflows/ci.yml:28:40"
```

[`regeneration_problems()`]({{ component_models_src_url }}/generators/__main__.py#L147-L170) checks for missing or extra mesh and companion files. For every path present on both sides, the SHA-256 checksums must match exactly. The regenerated manifest text must also match. The [comparison]({{ component_models_src_url }}/generators/__main__.py#L158-L170) reports file names and shows differences in the manifest. On failure the workflow uploads the available output as [`regenerated-meshes`]({{ component_models_src_url }}/.github/workflows/ci.yml#L41-L46).

??? example "The file and manifest comparisons"

    The [generation step]({{ component_models_src_url }}/generators/__main__.py#L152-L157) builds all parts, prepares the manifest text and collects the paths of both meshes and companion files.

    ```python title="__main__.py" linenums="152"
    --8<-- "{{ component_models_src_raw }}/generators/__main__.py:152:157"
    ```

    The [two paths passed to `sha256()`]({{ component_models_src_url }}/generators/__main__.py#L158-L170) refer to the fresh output and the checkout. The last comparison uses the text prepared above.

    ```python title="__main__.py" linenums="158"
    --8<-- "{{ component_models_src_raw }}/generators/__main__.py:158:170"
    ```

### Millimetre COLLADA files

A [close-up in Gazebo Classic]({{ component_models_src_url }}/README.md#millimetre-collada-files-for-close-ups-in-gazebo-classic) can lose detail when the loader merges nearby vertices. The [`--millimetre-collada` option]({{ component_models_src_url }}/generators/__main__.py#L233-L240) writes a second set of COLLADA files in a new directory. Their declared unit is 0.001 m. Follow one coordinate through the comparison. A loader that applies the unit should recover the original position.

<div role="img" aria-label="Compare the scaled position with the second export" markdown="block">

```mermaid
graph TD
  M["Coordinate in metres"] -->|times 1000| E["Expected value"]
  E --> C["Compare in mm"]
  F["Millimetre file"] --> C
```

</div>

[`check_millimetre_collada.py`]({{ component_models_src_url }}/scripts/check_millimetre_collada.py#L111-L173) requires the same relative file names, correct unit declarations and matching position array names and lengths. The checker rejects non-finite numbers. For each coordinate the absolute difference may be at most [1.01 × 10⁻⁶ times the magnitude of the expected value]({{ component_models_src_url }}/scripts/check_millimetre_collada.py#L44-L51). An expected zero must match exactly. The remaining XML must match after clearing the unit attributes and position array text. The elements stay in place.

??? example "File names, units and position arrays"

    The [unit definitions]({{ component_models_src_url }}/scripts/check_millimetre_collada.py#L44-L51) set the scale factor and the tolerance for rounding to seven significant digits.

    ```python title="check_millimetre_collada.py" linenums="44"
    --8<-- "{{ component_models_src_raw }}/scripts/check_millimetre_collada.py:44:51"
    ```

    Follow the [directory and file checks]({{ component_models_src_url }}/scripts/check_millimetre_collada.py#L111-L144) from the expected set of paths to the unit declarations and the list of position array identifiers.

    ```python title="check_millimetre_collada.py" linenums="111"
    --8<-- "{{ component_models_src_raw }}/scripts/check_millimetre_collada.py:111:144"
    ```

    In [`check_positions()`]({{ component_models_src_url }}/scripts/check_millimetre_collada.py#L146-L162), follow the scaled values through the length check, the finite check and the relative tolerance.

    ```python title="check_millimetre_collada.py" linenums="146"
    --8<-- "{{ component_models_src_raw }}/scripts/check_millimetre_collada.py:146:162"
    ```

??? example "The rest of the XML"

    The [last comparison]({{ component_models_src_url }}/scripts/check_millimetre_collada.py#L165-L173) applies the same helper to both files and compares the resulting bytes.

    ```python title="check_millimetre_collada.py" linenums="165"
    --8<-- "{{ component_models_src_raw }}/scripts/check_millimetre_collada.py:165:173"
    ```

    The [helper]({{ component_models_src_url }}/scripts/check_millimetre_collada.py#L98-L105) clears the attributes and text in a copy of each document.

    ```python title="check_millimetre_collada.py" linenums="98"
    --8<-- "{{ component_models_src_raw }}/scripts/check_millimetre_collada.py:98:105"
    ```

### Output directory protection

[`check_millimetre_option.py`]({{ component_models_src_url }}/scripts/check_millimetre_option.py#L269-L296) copies the generators and meshes into a fresh temporary directory for each case. The command requests the [Raspberry Pi camera]({{ component_models_src_url }}/scripts/check_millimetre_option.py#L43-L48). Trace the destination through the two possible outcomes.

<div role="img" aria-label="Expected result for each kind of destination" markdown="block">

```mermaid
graph TD
  P["Requested directory"] -->|unsafe or existing| R["Refuse<br/>no changes"]
  P -->|new and outside| W["One camera file"]
```

</div>

Before and after the command, a [snapshot]({{ component_models_src_url }}/scripts/check_millimetre_option.py#L81-L99) records directories, symbolic link targets and file checksums under the copied mesh and work directories.

??? example "The camera, cases and temporary directories"

    The [case settings]({{ component_models_src_url }}/scripts/check_millimetre_option.py#L43-L48) specify the camera file, the expected success message and the exit code for a refusal.

    ```python title="check_millimetre_option.py" linenums="43"
    --8<-- "{{ component_models_src_raw }}/scripts/check_millimetre_option.py:43:48"
    ```

    The [refusal cases]({{ component_models_src_url }}/scripts/check_millimetre_option.py#L204-L217) include destinations inside `meshes/` and existing directories containing symbolic or hard links. For a successful run, `NEW_FOLDER` names the output directory and `NEW_ENTRIES` lists every expected directory and file.

    ```python title="check_millimetre_option.py" linenums="204"
    --8<-- "{{ component_models_src_raw }}/scripts/check_millimetre_option.py:204:217"
    ```

    The [runner]({{ component_models_src_url }}/scripts/check_millimetre_option.py#L269-L293) gives each case fresh copies of the input directories. Follow the last two success cases through a missing directory and a repeated part name.

    ```python title="check_millimetre_option.py" linenums="269"
    --8<-- "{{ component_models_src_raw }}/scripts/check_millimetre_option.py:269:293"
    ```

    The [command and snapshot functions]({{ component_models_src_url }}/scripts/check_millimetre_option.py#L69-L99) control how often the part name appears and record each entry without following symbolic links.

    ```python title="check_millimetre_option.py" linenums="69"
    --8<-- "{{ component_models_src_raw }}/scripts/check_millimetre_option.py:69:99"
    ```

A [refused destination]({{ component_models_src_url }}/scripts/check_millimetre_option.py#L223-L236) must give exit code 2. The snapshot comparison detects a changed entry even when the command reports the expected error.

```python title="check_millimetre_option.py" linenums="223"
--8<-- "{{ component_models_src_raw }}/scripts/check_millimetre_option.py:223:236"
```

For a [valid destination]({{ component_models_src_url }}/scripts/check_millimetre_option.py#L239-L263), the command must exit with code 0, report one file and create exactly the expected entries. The file must declare millimetres and the original files must stay unchanged. Naming the part twice must still produce one file.

??? example "The success case for one or two copies of the camera name"

    [`check_new_folder()`]({{ component_models_src_url }}/scripts/check_millimetre_option.py#L239-L263) uses the same expected report and new entries for both values of `times_named`.

    ```python title="check_millimetre_option.py" linenums="239"
    --8<-- "{{ component_models_src_raw }}/scripts/check_millimetre_option.py:239:263"
    ```

## Mesh checks

The [Mesh checks job]({{ component_models_src_url }}/.github/workflows/ci.yml#L48-L64) installs the generator dependencies in its own container. [`check_meshes.py`]({{ component_models_src_url }}/scripts/check_meshes.py#L622-L635) reads the checkout's [manifest]({{ component_models_src_url }}/meshes/manifest.yaml), loads the [COLLADA 1.4.1 schema]({{ component_models_src_url }}/scripts/check_meshes.py#L546-L557) and compares the directory contents with the manifest. The schema describes valid XML for the format. The first run downloads the schema and every run verifies its SHA-256 checksum.

Follow one file from the manifest to the reader. The script checks structure before loading the geometry, so a failed read can still leave a useful explanation.

<div role="img" aria-label="Order of checks on a mesh file" markdown="block">

```mermaid
graph TD
  M["Manifest and files"] --> B["Bytes and headers"]
  B --> S["Format structure"]
  S --> G["Read triangles"]
  G --> C["Compare geometry"]
```

</div>

The [job steps]({{ component_models_src_url }}/.github/workflows/ci.yml#L59-L64) run the [unit tests](#unit-tests) after the mesh script succeeds.

```yaml title="ci.yml" linenums="59"
--8<-- "{{ component_models_src_raw }}/.github/workflows/ci.yml:59:64"
```

1. **Files:** [`check_folder_contents()`]({{ component_models_src_url }}/scripts/check_meshes.py#L573-L581) reports missing and extra paths. The [byte checks]({{ component_models_src_url }}/scripts/check_meshes.py#L179-L188) compare the exact size and SHA-256 digest. The [header check]({{ component_models_src_url }}/scripts/check_meshes.py#L520-L534) looks for the expected notices in the COLLADA header or companion file.
2. **Structure:** [COLLADA]({{ component_models_src_url }}/scripts/check_meshes.py#L322-L339) must satisfy the schema and declare metres and z up. Each triangle corner must have matching position and [normal indices]({{ component_models_src_url }}/scripts/check_meshes.py#L372-L382) from [separate sources]({{ component_models_src_url }}/scripts/check_meshes.py#L470-L484). A normal gives the surface direction used for shading. For glTF the root rotation must turn z up into y up. [`np.allclose`]({{ component_models_src_url }}/scripts/check_meshes.py#L509) checks each rotation component with the [NumPy 2.5.4]({{ component_models_src_url }}/generators/requirements.txt#L33) defaults. As documented for [`numpy.allclose` in the NumPy 2.5 manual](https://numpy.org/doc/2.5/reference/generated/numpy.allclose.html), the absolute tolerance is 10⁻⁸ and the relative tolerance is 10⁻⁵. Both formats must list the manifest's material and sub-part names in order.
3. **Readers:** [trimesh and pycollada]({{ component_models_src_url }}/scripts/check_meshes.py#L119-L141) load the triangles. The glTF reader turns the scene back to z up. The [triangle count]({{ component_models_src_url }}/scripts/check_meshes.py#L191-L195) must match exactly. Each coordinate of the [bounding box](index.md#from-dimensions-to-a-visual) may differ by at most [0.0000011 m]({{ component_models_src_url }}/scripts/check_meshes.py#L66-L74). As a [unit check]({{ component_models_src_url }}/scripts/check_meshes.py#L211-L219), the STL's longest extent must be greater than 5 mm and less than 0.5 m.
4. **Faces:** [`triangle_differences()`]({{ component_models_src_url }}/scripts/check_meshes.py#L239-L274) matches each COLLADA or glTF corner to the nearest STL vertex with a [search bound of 0.0000002 m]({{ component_models_src_url }}/scripts/check_meshes.py#L69-L74). Triangle order and the starting corner may change. The number of copies and the winding, the direction around a face, must agree. For [STL closure]({{ component_models_src_url }}/scripts/check_meshes.py#L293-L319), each directed edge needs exactly as many reverse edges. The checker rejects triangles with repeated corners.

??? example "The manifest, common checks and format selection"

    The [runner]({{ component_models_src_url }}/scripts/check_meshes.py#L627-L635) reads the manifest, loads the schema and checks the folder before visiting each file. Any problem makes the job fail.

    ```python title="check_meshes.py" linenums="627"
    --8<-- "{{ component_models_src_raw }}/scripts/check_meshes.py:627:635"
    ```

    The [schema loader]({{ component_models_src_url }}/scripts/check_meshes.py#L546-L557) checks the stored bytes even when the schema is already on disk.

    ```python title="check_meshes.py" linenums="546"
    --8<-- "{{ component_models_src_raw }}/scripts/check_meshes.py:546:557"
    ```

    The [directory comparison]({{ component_models_src_url }}/scripts/check_meshes.py#L573-L581) includes the companion files in the expected set.

    ```python title="check_meshes.py" linenums="573"
    --8<-- "{{ component_models_src_raw }}/scripts/check_meshes.py:573:581"
    ```

    The [two common lists]({{ component_models_src_url }}/scripts/check_meshes.py#L537-L540) separate checks on bytes from those that need triangle coordinates.

    ```python title="check_meshes.py" linenums="537"
    --8<-- "{{ component_models_src_raw }}/scripts/check_meshes.py:537:540"
    ```

    [`file_checks()`]({{ component_models_src_url }}/scripts/check_meshes.py#L595-L600) inserts the format checks between those lists.

    ```python title="check_meshes.py" linenums="595"
    --8<-- "{{ component_models_src_raw }}/scripts/check_meshes.py:595:600"
    ```

    The [per-file loop]({{ component_models_src_url }}/scripts/check_meshes.py#L610-L619) reports a repeated read error once. When another check raises an exception, the loop records the check's name and continues.

    ```python title="check_meshes.py" linenums="610"
    --8<-- "{{ component_models_src_raw }}/scripts/check_meshes.py:610:619"
    ```

??? example "File sizes, checksums and notices"

    The [checksum check]({{ component_models_src_url }}/scripts/check_meshes.py#L179-L188) reads the file once for both comparisons with the manifest.

    ```python title="check_meshes.py" linenums="179"
    --8<-- "{{ component_models_src_raw }}/scripts/check_meshes.py:179:188"
    ```

    The [notice check]({{ component_models_src_url }}/scripts/check_meshes.py#L520-L534) looks in the COLLADA header or reads the companion file for STL and glTF.

    ```python title="check_meshes.py" linenums="520"
    --8<-- "{{ component_models_src_raw }}/scripts/check_meshes.py:520:534"
    ```

??? example "COLLADA structure and corner indices"

    The [document check]({{ component_models_src_url }}/scripts/check_meshes.py#L322-L339) tests the schema, unit, up axis and the order of the materials and scene nodes.

    ```python title="check_meshes.py" linenums="322"
    --8<-- "{{ component_models_src_raw }}/scripts/check_meshes.py:322:339"
    ```

    The [input checks]({{ component_models_src_url }}/scripts/check_meshes.py#L470-L484) require a vertex input at offset 0 and a normal input at offset 1.

    ```python title="check_meshes.py" linenums="470"
    --8<-- "{{ component_models_src_raw }}/scripts/check_meshes.py:470:484"
    ```

    The [corner comparison]({{ component_models_src_url }}/scripts/check_meshes.py#L372-L382) separates alternating indices and checks both their range and their equality.

    ```python title="check_meshes.py" linenums="372"
    --8<-- "{{ component_models_src_raw }}/scripts/check_meshes.py:372:382"
    ```

??? example "glTF root rotation and name order"

    The [root rotation check]({{ component_models_src_url }}/scripts/check_meshes.py#L503-L517) compares the four components of a quaternion, a representation of rotation. The following comparisons check the names of the child nodes and materials.

    ```python title="check_meshes.py" linenums="503"
    --8<-- "{{ component_models_src_raw }}/scripts/check_meshes.py:503:517"
    ```

    For each dimensionless component, `np.allclose` allows an absolute difference up to `atol` + `rtol` × the magnitude of the expected value. The second and third components are both zero in the expected rotation, so only the absolute tolerance of 10⁻⁸ applies to them.

??? example "Triangle counts, bounds and units"

    The [readers]({{ component_models_src_url }}/scripts/check_meshes.py#L119-L141) return triangle corners in the mesh frame. Look for the rotation applied to glTF coordinates.

    ```python title="check_meshes.py" linenums="119"
    --8<-- "{{ component_models_src_raw }}/scripts/check_meshes.py:119:141"
    ```

    The [tolerances]({{ component_models_src_url }}/scripts/check_meshes.py#L66-L74) allow for rounding in the manifest and in the files.

    ```python title="check_meshes.py" linenums="66"
    --8<-- "{{ component_models_src_raw }}/scripts/check_meshes.py:66:74"
    ```

    The [geometry comparisons]({{ component_models_src_url }}/scripts/check_meshes.py#L191-L219) count the triangles, find the extremes on each axis and test the largest STL dimension.

    ```python title="check_meshes.py" linenums="191"
    --8<-- "{{ component_models_src_raw }}/scripts/check_meshes.py:191:219"
    ```

??? example "Copies, winding and reverse edges"

    [`check_same_triangles()`]({{ component_models_src_url }}/scripts/check_meshes.py#L277-L290) selects the STL for the same mesh as the reference for each comparison.

    ```python title="check_meshes.py" linenums="277"
    --8<-- "{{ component_models_src_raw }}/scripts/check_meshes.py:277:290"
    ```

    The [nearest vertex search and counts]({{ component_models_src_url }}/scripts/check_meshes.py#L253-L274) assign STL vertex numbers, count triangles and look for missing faces that reappear with the opposite winding.

    ```python title="check_meshes.py" linenums="253"
    --8<-- "{{ component_models_src_raw }}/scripts/check_meshes.py:253:274"
    ```

    The [closure check]({{ component_models_src_url }}/scripts/check_meshes.py#L293-L319) looks for repeated corners, then compares forward and backward edge counts.

    ```python title="check_meshes.py" linenums="293"
    --8<-- "{{ component_models_src_raw }}/scripts/check_meshes.py:293:319"
    ```

Find the installed-file checks in the [unit test index](#unit-tests), or follow the examples for [triangle comparisons](#triangle-comparisons) and [25 mm caster dimensions](#the-25-mm-caster).

## glTF validator

The [glTF validator job]({{ component_models_src_url }}/.github/workflows/ci.yml#L66-L76) installs the Khronos validator from the [locked dependencies]({{ component_models_src_url }}/scripts/gltf-validator/package-lock.json) in a Node.js container. Compare these example reports for a single file. An informational message alone leaves the file accepted. Adding one warning makes the job fail.

<div role="img" aria-label="Example validator reports with and without a warning" markdown="block">

```mermaid
graph TD
  A["0 errors, 0 warnings<br/>1 info"] --> P["Pass<br/>0 failed files"]
  B["0 errors, 1 warning<br/>1 info"] --> F["Fail<br/>1 failed file"]
```

</div>

The [workflow]({{ component_models_src_url }}/.github/workflows/ci.yml#L69-L76) passes all matching [`.glb` files]({{ component_models_src_url }}/.github/workflows/ci.yml#L76) to the validator script.

```yaml title="ci.yml" linenums="69"
--8<-- "{{ component_models_src_raw }}/.github/workflows/ci.yml:69:76"
```

[`validate.js`]({{ component_models_src_url }}/scripts/gltf-validator/validate.js#L11-L26) passes each file's bytes to the validator. Follow the error and warning counts from the report to the failure count. Each affected file adds one, however many issues the file has.

```javascript title="validate.js" linenums="11"
--8<-- "{{ component_models_src_raw }}/scripts/gltf-validator/validate.js:11:26"
```

## ROS builds

The [ROS job matrix]({{ component_models_src_url }}/.github/workflows/ci.yml#L78-L103) selects a container, a build tool, a lookup command and the ROS major version. Each run checks out the package in a workspace, sources ROS, then builds and installs into [`/tmp/install`]({{ component_models_src_url }}/.github/workflows/ci.yml#L119). Follow each route to the same file check.

<div role="img" aria-label="Three build routes to the installed package check" markdown="block">

```mermaid
graph TD
  N["Noetic"] --> C["catkin"]
  N --> B["colcon"]
  H["Humble"] --> B
  C --> I["Find and check<br/>installed package"]
  B --> I
```

</div>

| Environment | Build | Lookup after sourcing the install |
|:--|:--|:--|
| ROS 1 Noetic with catkin | [`catkin_make_isolated`]({{ component_models_src_url }}/.github/workflows/ci.yml#L86-L90) | [`rospack find`]({{ component_models_src_url }}/.github/workflows/ci.yml#L91) |
| ROS 1 Noetic with colcon | [`colcon build`]({{ component_models_src_url }}/.github/workflows/ci.yml#L92-L96) | [`rospack find`]({{ component_models_src_url }}/.github/workflows/ci.yml#L97) |
| ROS 2 Humble with colcon | [`colcon build`]({{ component_models_src_url }}/.github/workflows/ci.yml#L98-L102) | [`ros2 pkg prefix`]({{ component_models_src_url }}/.github/workflows/ci.yml#L103) |

The two Noetic builds install different files. Only the Noetic build with colcon lets [`check_install.py`]({{ component_models_src_url }}/scripts/check_install.py#L311-L343) check the package scripts and environment hooks that colcon installs for ROS 1. The hooks set search paths that help ROS find packages. These [colcon files]({{ component_models_src_url }}/scripts/check_install.py#L55-L68) are optional in a ROS 1 installation. Each file present [must be readable]({{ component_models_src_url }}/scripts/check_install.py#L204-L218).

??? example "The three build and lookup commands"

    Each [matrix entry]({{ component_models_src_url }}/.github/workflows/ci.yml#L85-L103) pairs the build command with the lookup for that ROS version. Compare the three `setup` commands. Only the Noetic build with colcon needs an installer. The other two run `true`, which succeeds without changing the container.

    ```yaml title="ci.yml" linenums="85"
    --8<-- "{{ component_models_src_raw }}/.github/workflows/ci.yml:85:103"
    ```

The [Noetic colcon setup]({{ component_models_src_url }}/.github/workflows/ci.yml#L95) runs [`install_noetic_colcon.sh`]({{ component_models_src_url }}/scripts/install_noetic_colcon.sh#L4-L20) before the build. Use the script only in the [disposable `ros:noetic-ros-base` container]({{ component_models_src_url }}/CONTRIBUTING.md#the-ros-package-check). The script replaces the container's ROS snapshot source with `packages.ros.org`.

??? example "How the Noetic container gets colcon"

    [`install_noetic_colcon.sh`]({{ component_models_src_url }}/scripts/install_noetic_colcon.sh#L4-L20) checks the SHA-256 checksum of the `ros-apt-source` package for Ubuntu Focal before removing the snapshot source. If the checksum matches, the script installs the new source, updates the package lists and installs `python3-colcon-common-extensions`.

    ```bash title="install_noetic_colcon.sh" linenums="4"
    --8<-- "{{ component_models_src_raw }}/scripts/install_noetic_colcon.sh:4:20"
    ```

The [shared steps]({{ component_models_src_url }}/.github/workflows/ci.yml#L111-L119) run `matrix.setup` before sourcing ROS and building the package. The lookup must succeed. The workflow passes the fixed install prefix and ROS version to `check_install.py`. The workflow never compares the lookup output with the prefix.

```yaml title="ci.yml" linenums="111"
--8<-- "{{ component_models_src_raw }}/.github/workflows/ci.yml:111:119"
```

The script reads the **installed manifest** under [`share/robot_component_models`]({{ component_models_src_url }}/scripts/check_install.py#L316-L324). The [inventory]({{ component_models_src_url }}/scripts/check_install.py#L165-L201) must include the mesh files, their companion files, provenance pages, frame pictures, generator Python files and [package files]({{ component_models_src_url }}/scripts/check_install.py#L52-L68). Only the listed build tool extras are allowed for that ROS version.

The [final checks]({{ component_models_src_url }}/scripts/check_install.py#L333-L343) require readable files, exact mesh checksums and byte-identical copies of the checkout's provenance pages. The [relative file links]({{ component_models_src_url }}/scripts/check_install.py#L282-L308) in those pages must resolve to readable installed files. The check skips external URLs and links within the same page.

??? example "The installed files and the links between them"

    Both entries in [`BUILD_TOOL_FILES`]({{ component_models_src_url }}/scripts/check_install.py#L52-L68) allow the scripts in `COLCON_PACKAGE`. The ROS 1 entry also allows `COLCON_HOOKS_ROS1`. The ROS 2 entry also allows `AMENT_FILES`.

    ```python title="check_install.py" linenums="52"
    --8<-- "{{ component_models_src_raw }}/scripts/check_install.py:52:68"
    ```

    The [inventory and checks]({{ component_models_src_url }}/scripts/check_install.py#L316-L343) start with the installed manifest. Follow the set of readable paths to the checksum and link checks.

    ```python title="check_install.py" linenums="316"
    --8<-- "{{ component_models_src_raw }}/scripts/check_install.py:316:343"
    ```

    The [link filter]({{ component_models_src_url }}/scripts/check_install.py#L298-L308) drops the fragment after `#`, skips empty paths and URL schemes, then resolves the remaining paths relative to the installed page.

    ```python title="check_install.py" linenums="298"
    --8<-- "{{ component_models_src_raw }}/scripts/check_install.py:298:308"
    ```

## Code style

The [Code style job]({{ component_models_src_url }}/.github/workflows/ci.yml#L121-L136) creates a Python environment with [pinned tools]({{ component_models_src_url }}/scripts/requirements-lint.txt). The package's [`setup.cfg`]({{ component_models_src_url }}/setup.cfg#L8-L21) sets a 99-character line limit for flake8. The type checker mypy targets Python 3.8 and requires type annotations on function definitions.

For the length check, compare an ordinary line of Python at the limit with one that is a character longer.

<div role="img" aria-label="Example lines at and just beyond the flake8 length limit" markdown="block">

```mermaid
graph TD
  A["99 characters"] --> P["Pass<br/>at limit"]
  B["100 characters"] --> F["Fail<br/>1 over limit"]
```

</div>

For the type check, the caster's [`check_wheel_space()`](index.md#base-and-rounded-corners) takes no arguments and declares `-> None` as its return type. That signature passes the annotation check. Omitting the return type would fail the check.

The [job steps]({{ component_models_src_url }}/.github/workflows/ci.yml#L131-L136) check style before types in the same three directories. Both commands must exit successfully.

```yaml title="ci.yml" linenums="131"
--8<-- "{{ component_models_src_raw }}/.github/workflows/ci.yml:131:136"
```

??? example "The line length and type annotation settings"

    Read [`max-line-length` and `disallow_untyped_defs`]({{ component_models_src_url }}/setup.cfg#L8-L21) to identify the two checks.

    ```ini title="setup.cfg" linenums="8"
    --8<-- "{{ component_models_src_raw }}/setup.cfg:8:21"
    ```

## Unit tests

The [Mesh checks job](#mesh-checks) uses Python's [`unittest` discovery]({{ component_models_src_url }}/.github/workflows/ci.yml#L63-L64) to find tests in the package's `tests/` directory. The table groups all **268 cases** by test file in discovery order. Some rows link to the worked examples below, which are grouped by topic. The linked files explain the other cases through test names and docstrings.

Each class contributes one case per test method, including inherited methods. All iterations of a [`subTest`]({{ component_models_src_url }}/tests/test_registrations.py#L44-L45) loop belong to one case.

| Cases | Test file and what its cases check |
|--:|:--|
| 9 | [`test_board_parts.py`]({{ component_models_src_url }}/tests/test_board_parts.py): contact rows on shifted connector tongues, openings and material errors. |
| 39 | [`test_check_install.py`]({{ component_models_src_url }}/tests/test_check_install.py): files in the checkout and installation, their contents, links, file types and read errors. |
| 10 | [`test_check_meshes.py`]({{ component_models_src_url }}/tests/test_check_meshes.py): rounding, face counts, positions and winding in [triangle comparisons](#triangle-comparisons). |
| 20 | [`test_collada_normals.py`]({{ component_models_src_url }}/tests/test_collada_normals.py): corner indices, references to position and normal arrays, and error messages. |
| 37 | [`test_dg01d_e_gearmotor.py`]({{ component_models_src_url }}/tests/test_dg01d_e_gearmotor.py): limits on gearmotor dimensions, the shapes of the housing, shaft and fittings, and their materials. |
| 21 | [`test_generators_command.py`]({{ component_models_src_url }}/tests/test_generators_command.py): part selection, [reference files](#generator-command), temporary paths and ways to start worker processes. |
| 5 | [`test_gltf_colours.py`]({{ component_models_src_url }}/tests/test_gltf_colours.py): conversion to linear colour values while keeping the original opacity. |
| 16 | [`test_jetson_nano.py`]({{ component_models_src_url }}/tests/test_jetson_nano.py): connector openings and how the module and fasteners sit on the board. |
| 10 | [`test_mesh_export.py`]({{ component_models_src_url }}/tests/test_mesh_export.py): surface order, triangle groups, rail colours and errors in material classification. |
| 6 | [`test_millimetre_checker.py`]({{ component_models_src_url }}/tests/test_millimetre_checker.py): file selection, missing or extra files and unknown part names. |
| 10 | [`test_port_depths.py`]({{ component_models_src_url }}/tests/test_port_depths.py): distance to the first solid inside a port and the shape of the USB-C tongue. |
| 7 | [`test_registrations.py`]({{ component_models_src_url }}/tests/test_registrations.py): a view, one overview entry, a frame figure, both pictures, a provenance page and a README link for each part. The [caster examples](#part-registrations) check placements and frame drawings. |
| 2 | [`test_rplidar_a1.py`]({{ component_models_src_url }}/tests/test_rplidar_a1.py): connector material order and rejection of a misspelled material key. |
| 3 | [`test_swivel_caster.py`]({{ component_models_src_url }}/tests/test_swivel_caster.py): the generator must reject a gap between the fork arms narrower than the hub. The two [axle clearance checks](#clearances-at-the-axle) use the 30 mm caster's own dimensions. |
| 42 | [`test_swivel_caster_25mm.py`]({{ component_models_src_url }}/tests/test_swivel_caster_25mm.py): mounting, dimensions, frames, axle position, interference and invalid geometry on the [25 mm caster](#the-25-mm-caster). |
| 31 | [`test_tt_motor_wheel_65mm.py`]({{ component_models_src_url }}/tests/test_tt_motor_wheel_65mm.py): hub, rim, fins and pin seats on the drive wheel, including detection of damaged features. |

??? example "How 17 test methods give 21 generator command cases"

    The [two subclasses]({{ component_models_src_url }}/tests/test_generators_command.py#L325-L357) each inherit two tests of temporary paths through symbolic links. The `spawn` and `forkserver` start methods therefore add four runs to the 17 tests defined in the file.

    ```python title="test_generators_command.py" linenums="325"
    --8<-- "{{ component_models_src_raw }}/tests/test_generators_command.py:325:357"
    ```

A fixture is the setup shared by tests. A probe is a point used to query a solid. A distance tolerance tells you how far the result may differ from the expected distance. Some tests use [`delta`]({{ component_models_src_url }}/tests/test_swivel_caster_25mm.py#L77) for an absolute tolerance. Others use [`places`]({{ component_models_src_url }}/tests/test_port_depths.py#L70) to round the difference before comparing with zero.

### Triangle comparisons

Comparing triangle lists in order would reject a mesh whose faces were simply written in a different order. The check allows the faces to move in the list and each triangle to start at a different corner. The direction around each face, called the winding, must stay the same.

Trace the corners of one face from A B C. Moving the last corner to the front gives C A B. Reading the corners backwards gives C B A.

<div role="img" aria-label="Two changes to the corner order of one triangular face" markdown="block">

```mermaid
graph LR
  A["A B C"] -->|cycle| B["C A B<br/>same face"]
  A -->|reverse| C["C B A<br/>opposite winding"]
```

</div>

??? example "The four faces and the reversal of one face"

    [`tetrahedron()` and `with_reversed_face()`]({{ component_models_src_url }}/tests/test_check_meshes.py#L31-L54) start with a solid made of four triangular faces. The second helper copies the corners and reverses the order on just one face.

    ```python title="test_check_meshes.py" linenums="31"
    --8<-- "{{ component_models_src_raw }}/tests/test_check_meshes.py:31:54"
    ```

The helper [`differences()`]({{ component_models_src_url }}/tests/test_check_meshes.py#L63-L66) rounds the reference coordinates to binary STL precision by converting them to `float32`. The comparison uses the [vertex search bound from Mesh checks](#mesh-checks).

```python title="test_check_meshes.py" linenums="63"
--8<-- "{{ component_models_src_raw }}/tests/test_check_meshes.py:63:66"
```

The [test of a different face order]({{ component_models_src_url }}/tests/test_check_meshes.py#L74-L76) reverses the list of faces and cycles each face's corners. The positive shift in `np.roll` puts each face's last corner first. The expected list of differences is empty.

```python title="test_check_meshes.py" linenums="74"
--8<-- "{{ component_models_src_raw }}/tests/test_check_meshes.py:74:76"
```

The [reversal test]({{ component_models_src_url }}/tests/test_check_meshes.py#L82-L84) changes the winding of one face. The result must contain only `OPPOSITE_WINDING`, the diagnostic for a single face with the opposite winding.

```python title="test_check_meshes.py" linenums="82"
--8<-- "{{ component_models_src_raw }}/tests/test_check_meshes.py:82:84"
```

### Generator command

A [regeneration check](#regenerate-meshes) could report a difference and still overwrite the file a contributor needs to inspect. The test deliberately changes a reference file. The command's output shows whether the check noticed the change. Two separate comparisons show what remained in the reference directory.

The [test inputs]({{ component_models_src_url }}/tests/test_generators_command.py#L28-L34) select the Raspberry Pi camera and name the companion file for its STL mesh. The value of `MARKER` is the replacement text for that file.

```python title="test_generators_command.py" linenums="28"
--8<-- "{{ component_models_src_raw }}/tests/test_generators_command.py:28:34"
```

??? example "The camera template and the marked copy"

    [`setUpClass()`]({{ component_models_src_url }}/tests/test_generators_command.py#L100-L112) copies the generators into a temporary directory, limits the part list to the camera and generates the reference files once for the class.

    ```python title="test_generators_command.py" linenums="100"
    --8<-- "{{ component_models_src_raw }}/tests/test_generators_command.py:100:112"
    ```

    [`setUp()`]({{ component_models_src_url }}/tests/test_generators_command.py#L119-L131) makes a fresh copy for each test. The snapshot and directory times are recorded after the marker is in place.

    ```python title="test_generators_command.py" linenums="119"
    --8<-- "{{ component_models_src_raw }}/tests/test_generators_command.py:119:131"
    ```

The [test of a changed reference file]({{ component_models_src_url }}/tests/test_generators_command.py#L244-L250) runs `--check`. The command must exit with code 1 and print the marked file's relative path followed by `: regenerated file differs` on standard output. The last assertion checks what happened to the reference files.

```python title="test_generators_command.py" linenums="244"
--8<-- "{{ component_models_src_raw }}/tests/test_generators_command.py:244:250"
```

??? example "The command in the temporary copy"

    [`run_command()`]({{ component_models_src_url }}/tests/test_generators_command.py#L133-L135) passes the path of the copied repository and the arguments to the command helper.

    ```python title="test_generators_command.py" linenums="133"
    --8<-- "{{ component_models_src_raw }}/tests/test_generators_command.py:133:135"
    ```

    [`run_generators()`]({{ component_models_src_url }}/tests/test_generators_command.py#L46-L56) uses the default process start method for this call. The helper captures the command's output and returns the result even when the command fails.

    ```python title="test_generators_command.py" linenums="46"
    --8<-- "{{ component_models_src_raw }}/tests/test_generators_command.py:46:56"
    ```

[`assert_reference_unchanged()`]({{ component_models_src_url }}/tests/test_generators_command.py#L137-L144) requires an exact match for both the snapshot of `meshes/`, including the marked file, and the directory modification times.

```python title="test_generators_command.py" linenums="137"
--8<-- "{{ component_models_src_raw }}/tests/test_generators_command.py:137:144"
```

??? example "What the two comparisons observe"

    Compare the paths recorded by [`snapshot()` and `folder_times()`]({{ component_models_src_url }}/tests/test_generators_command.py#L59-L92). The snapshot maps relative paths to file checksums, directory markers or symbolic link targets. The times cover the root directory and its subdirectories. Creating and deleting a temporary file can change a directory's time even when the final snapshot matches.

    ```python title="test_generators_command.py" linenums="59"
    --8<-- "{{ component_models_src_raw }}/tests/test_generators_command.py:59:92"
    ```

### Part registrations

A picture file can exist with the wheel drawn in the wrong place. Two tests check the data that the [picture scripts](index.md#pictures-of-a-part) use. Neither test checks the rendered pixels or establishes fit on a robot.

The [`CASTERS`]({{ component_models_src_url }}/tests/test_registrations.py#L22) mapping supplies the 30 mm and 25 mm casters. Each test checks both sizes in separate subtests.

```python title="test_registrations.py" linenums="22"
--8<-- "{{ component_models_src_raw }}/tests/test_registrations.py:22:22"
```

Follow the two branches from the same generator parameters. The assembled view uses metres for mesh translations. The frame drawing uses millimetres for bore centres and the mounting plane.

<div role="img" aria-label="One set of caster parameters supplies two sets of picture checks" markdown="block">

```mermaid
graph LR
  C["Caster parameters"] --> A["Mesh paths<br/>and offsets"]
  C --> B["Bores, plane<br/>and labels"]
```

</div>

The base stays at the origin. The fork moves along x to the swivel axis. For the wheel, add the swivel and axle x offsets before dividing by 1000. Divide the axle z offset by 1000 as well. For the [25 mm caster](index.md#the-25-mm-swivel-caster), the wheel centre in the base frame is at x = −0.0153 m, y = 0 m and z = −0.01725 m.

The [placement test]({{ component_models_src_url }}/tests/test_registrations.py#L42-L52) reads the base, fork and wheel placements in order. The COLLADA paths must match the part directory and each mesh name in `FRAMES`, with the `.dae` extension. Each translation must match exactly in metres.

```python title="test_registrations.py" linenums="42"
--8<-- "{{ component_models_src_raw }}/tests/test_registrations.py:42:52"
```

The [frame test]({{ component_models_src_url }}/tests/test_registrations.py#L54-L66) calls each caster's figure function. The four bore centres use both signs of each half spacing around the swivel axis, at the standoff top height. `assertCountEqual` ignores order and counts duplicates. The test requires exactly one mounting plane, with the [positive z normal]({{ component_models_src_url }}/scripts/render_frames.py#L64) and the standoff top height. The labels must match the mesh names in order. All comparisons are exact.

```python title="test_registrations.py" linenums="54"
--8<-- "{{ component_models_src_raw }}/tests/test_registrations.py:54:66"
```

### The 25 mm caster

A wheel built at its own origin can pass a diameter check while missing the axle. Use the [caster side view](index.md#the-25-mm-swivel-caster) to locate the three origins. The tests work on CadQuery solids in millimetres. The [picture registrations](#part-registrations) check the corresponding placements in the assembled view.

The eight rows below group the cases for this caster by the feature or failure they check.

| Cases | What the tests do | Expected result |
|--:|:--|:--|
| 8 | [Locate the standoffs, bores, plate, kingpin and screw heads]({{ component_models_src_url }}/tests/test_swivel_caster_25mm.py#L86-L173) | Four centres at the inferred spacing, through holes in the lugs, blind bores in the standoffs, the specified outline, rounds and recesses. |
| 3 | [Probe the stepped cap and the underside of the cup, then position the fork]({{ component_models_src_url }}/tests/test_swivel_caster_25mm.py#L175-L209) | The cap leaves the lower head exposed. A wider step would reach steel. The single valid fork solid clears the fixed steel by more than 0.001 mm. |
| 6 | [Read the placed wheel's bounds and probe both sides]({{ component_models_src_url }}/tests/test_swivel_caster_25mm.py#L211-L281) | The diameter and overall height match the readings. The hub projects past the recessed faces. The crown falls away to the rounded shoulders. |
| 7 | [Probe the arm faces, flares, folds, bridge faces and bends, then check the trimmed outline]({{ component_models_src_url }}/tests/test_swivel_caster_25mm.py#L283-L385) | The flat arms have the measured span and thickness. Probes on opposite sides of each [flared face](index.md#fork-and-axle) find steel and free space. The bridge clears the tread. |
| 1 | [Locate the axle centre along x]({{ component_models_src_url }}/tests/test_swivel_caster_25mm.py#L387-L392) | The distance behind the swivel axis matches the [estimated trail of 14.3 mm](#axle-position-along-x) within 0.001 mm. |
| 2 | [Probe both axle ends]({{ component_models_src_url }}/tests/test_swivel_caster_25mm.py#L394-L422) | The 9.3 mm end has a shoulder and dome on the negative y side. The 7 mm end has a recessed centre on the positive y side. The [side assignments and shapes are estimates]({{ component_models_src_url }}/provenance/swivel_caster_25mm.md#fork-and-axle). |
| 13 | [Substitute incompatible dimensions]({{ component_models_src_url }}/tests/test_swivel_caster_25mm.py#L424-L517) | The constructor or build rejects interference, misplaced arms, impossible bends, a cap too deep or wide, an oversized axle round or incompatible tread and dish shapes. Each case checks the error message. |
| 2 | [Intersect the placed wheel with the steel and axle separately]({{ component_models_src_url }}/tests/test_swivel_caster_25mm.py#L519-L527) | Both shared volumes are exactly zero. The distances must also match the design clearances. |

??? example "Shared measurements, design clearances and probe settings"

    The [caliper readings]({{ component_models_src_url }}/tests/test_swivel_caster_25mm.py#L18-L34) include the span from the plate's front long edge to the back of the tread. The tests use the readings to estimate the trail and calculate the hole spacing and the gap between the arms.

    ```python title="test_swivel_caster_25mm.py" linenums="18"
    --8<-- "{{ component_models_src_raw }}/tests/test_swivel_caster_25mm.py:18:34"
    ```

    The [design clearances]({{ component_models_src_url }}/tests/test_swivel_caster_25mm.py#L38-L40) distinguish the gap beside the hub from the radial gap around the axle.

    ```python title="test_swivel_caster_25mm.py" linenums="38"
    --8<-- "{{ component_models_src_raw }}/tests/test_swivel_caster_25mm.py:38:40"
    ```

    The [probe settings]({{ component_models_src_url }}/tests/test_swivel_caster_25mm.py#L49-L51) place a typical probe 0.2 mm outside an expected face. The allowed error in the distance is 0.001 mm. This tolerance applies to the solid geometry and says nothing about the caliper's accuracy.

    ```python title="test_swivel_caster_25mm.py" linenums="49"
    --8<-- "{{ component_models_src_raw }}/tests/test_swivel_caster_25mm.py:49:51"
    ```

The [shared fixture]({{ component_models_src_url }}/tests/test_swivel_caster_25mm.py#L63-L71) builds the [base, fork and wheel](index.md#dimensions-and-build-order) once. The fixture moves the wheel to the axle in the **fork frame**. Selecting the largest fixed steel solid keeps the separate bearing balls out of the plate measurements.

```python title="test_swivel_caster_25mm.py" linenums="63"
--8<-- "{{ component_models_src_raw }}/tests/test_swivel_caster_25mm.py:63:71"
```

??? example "Distance from a point and distance between solids"

    The [distance helpers]({{ component_models_src_url }}/tests/test_swivel_caster_25mm.py#L73-L84) use different inputs. `assert_distance()` compares the distance from a point to the nearest surface with the expected distance. `distance()` returns the shortest distance between the placed wheel and the chosen group of fork solids.

    ```python title="test_swivel_caster_25mm.py" linenums="73"
    --8<-- "{{ component_models_src_raw }}/tests/test_swivel_caster_25mm.py:73:84"
    ```

Trace the two translations separately. The wheel moves to the axle for the [hub and bore checks](#clearances-at-the-axle). For the fixed steel check, the fork moves to the swivel axis in the **base frame**.

<div role="img" aria-label="The two frame translations used by the caster tests" markdown="block">

```mermaid
graph TD
  W["Wheel at origin"] -->|move to axle| F["Wheel in fork frame"]
  S["Fork steel"] -->|move to swivel| B["Steel in base frame"]
  F --> G["Hub and bore gaps"]
  B --> C["Fixed steel gap"]
```

</div>

The [fixed steel clearance test]({{ component_models_src_url }}/tests/test_swivel_caster_25mm.py#L204-L209) translates the fork steel along x by the swivel offset. The result must be one valid solid. The gap to the fixed steel must be **strictly greater than 0.001 mm**. The test covers the wheel pointing straight back. Other swivel angles remain unchecked.

```python title="test_swivel_caster_25mm.py" linenums="204"
--8<-- "{{ component_models_src_raw }}/tests/test_swivel_caster_25mm.py:204:209"
```

#### Mounting pattern

Using the outside screw spans as the hole spacing would put the standoffs too far apart. Subtract one 5 mm head diameter from each of the [measured spans](#the-25-mm-caster). The centres are 28.5 mm − 5 mm = **23.5 mm** apart along x and 34.5 mm − 5 mm = **29.5 mm** apart along y. Take both signs of each half spacing around the [swivel axis](index.md#the-25-mm-swivel-caster) to get the four expected centres.

The [standoff test]({{ component_models_src_url }}/tests/test_swivel_caster_25mm.py#L86-L96) requires four brass solids. For each bounding box, the length along z must be 10 mm and the [chosen top height]({{ component_models_src_url }}/generators/swivel_caster_25mm.py#L132) must be z = 15 mm, each within 0.001 mm. After rounding the observed x and y coordinates in millimetres to three decimal places, the set of centres must match `POST_CENTRES` exactly.

```python title="test_swivel_caster_25mm.py" linenums="86"
--8<-- "{{ component_models_src_raw }}/tests/test_swivel_caster_25mm.py:86:96"
```

#### Axle position along x

The [fixture](#the-25-mm-caster) places the wheel at the generator's [`AXLE_X`](index.md#dimensions-and-build-order). The wheel could line up with the axle even if both were too far back. The test therefore calculates the [estimated trail](index.md#the-25-mm-swivel-caster) from the tread span, plate width and wheel diameter in the test file.

The [axle test]({{ component_models_src_url }}/tests/test_swivel_caster_25mm.py#L387-L392) rounds the trail to one decimal place and changes the sign because the axle lies behind the swivel axis. The test reads the bounding box of the solid that [`make_axle()`](index.md#fork-and-axle) placed in the fork. The midpoint between the smallest and largest x coordinates must be **−14.3 mm** within 0.001 mm.

```python title="test_swivel_caster_25mm.py" linenums="387"
--8<-- "{{ component_models_src_raw }}/tests/test_swivel_caster_25mm.py:387:392"
```

#### Wheel height and bridge clearance

The [placed wheel](#the-25-mm-caster) must span 25.5 mm along z. From the open standoff ends to the lowest point on the tread, the height must be 45 mm. Each comparison allows 0.001 mm. Checking both catches a wheel of the right diameter at the wrong height.

The [wheel test]({{ component_models_src_url }}/tests/test_swivel_caster_25mm.py#L211-L223) also probes the narrow flat on each side of the tread. The [12.71 mm tread width is tentative]({{ component_models_src_url }}/provenance/swivel_caster_25mm.md#measurements) because the caliper may have touched the hub. Each probe sits 0.2 mm beyond half that width. The nearest surface must be 0.2 mm from the probe, within 0.001 mm.

```python title="test_swivel_caster_25mm.py" linenums="211"
--8<-- "{{ component_models_src_raw }}/tests/test_swivel_caster_25mm.py:211:223"
```

The [axle height and tread radius](index.md#the-25-mm-swivel-caster) put the tread top at z = −17.25 mm + 12.75 mm = −4.5 mm. The [estimated underside of the bridge]({{ component_models_src_url }}/generators/swivel_caster_25mm.py#L199) is at z = −3.75 mm. The expected gap is −3.75 mm − (−4.5 mm) = **0.75 mm**.

The [bridge test]({{ component_models_src_url }}/tests/test_swivel_caster_25mm.py#L345-L349) places a probe at the tread top directly above the axle centre. The nearest fork steel must be 0.75 mm away, within 0.001 mm.

```python title="test_swivel_caster_25mm.py" linenums="345"
--8<-- "{{ component_models_src_raw }}/tests/test_swivel_caster_25mm.py:345:349"
```

The [contact test]({{ component_models_src_url }}/tests/test_swivel_caster_25mm.py#L424-L428) sets the bridge underside to the height of the tread top. With no gap left, [`make_fork()`](index.md#fork-and-axle) must raise `ValueError` with a message matching `bridge must clear the tread`.

```python title="test_swivel_caster_25mm.py" linenums="424"
--8<-- "{{ component_models_src_raw }}/tests/test_swivel_caster_25mm.py:424:428"
```

#### Clearances at the axle

Trace the [placed wheel](#the-25-mm-caster) to the fork steel and the axle separately. Two solids can touch without overlapping. Their shared volume and nearest distance can then both be zero. The volume check alone would miss contact.

- **Fork steel:** the [measured arm span and thickness]({{ component_models_src_url }}/provenance/swivel_caster_25mm.md#measurements) leave 18 mm − 2 × 1.4 mm = 15.2 mm between the arms. Half that span minus the [estimated hub half width]({{ component_models_src_url }}/generators/swivel_caster_25mm.py#L229) gives 7.6 mm − 7.2 mm = **0.4 mm** per side.
- **Axle:** the [bore radius]({{ component_models_src_url }}/generators/swivel_caster_25mm.py#L237) exceeds the shaft radius by the [design clearance]({{ component_models_src_url }}/generators/swivel_caster_25mm.py#L219) of **0.1 mm**.

The [two intersection tests]({{ component_models_src_url }}/tests/test_swivel_caster_25mm.py#L519-L527) each require a shared volume of exactly 0 mm³. The nearest distance must match the corresponding side or radial clearance within 0.001 mm.

```python title="test_swivel_caster_25mm.py" linenums="519"
--8<-- "{{ component_models_src_raw }}/tests/test_swivel_caster_25mm.py:519:527"
```
