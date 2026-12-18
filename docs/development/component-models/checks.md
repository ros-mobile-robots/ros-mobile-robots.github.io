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

Follow the same job into the tests for [installed files](#installed-files), [triangle comparisons](#triangle-comparisons) or [25 mm caster dimensions](#the-25-mm-caster).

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

??? example "The three build and lookup commands"

    Each [matrix entry]({{ component_models_src_url }}/.github/workflows/ci.yml#L85-L103) pairs the build command with the lookup for that ROS version.

    ```yaml title="ci.yml" linenums="85"
    --8<-- "{{ component_models_src_raw }}/.github/workflows/ci.yml:85:103"
    ```

The [shared steps]({{ component_models_src_url }}/.github/workflows/ci.yml#L111-L119) require the lookup to succeed. The workflow passes the fixed install prefix and ROS version to [`check_install.py`]({{ component_models_src_url }}/scripts/check_install.py#L311-L343). The workflow never compares the lookup output with the prefix.

```yaml title="ci.yml" linenums="111"
--8<-- "{{ component_models_src_raw }}/.github/workflows/ci.yml:111:119"
```

The script reads the **installed manifest** under [`share/robot_component_models`]({{ component_models_src_url }}/scripts/check_install.py#L316-L324). The [inventory]({{ component_models_src_url }}/scripts/check_install.py#L165-L201) must include the mesh files, their companion files, provenance pages, frame pictures, generator Python files and [package files]({{ component_models_src_url }}/scripts/check_install.py#L52-L68). Only the listed build tool extras are allowed for that ROS version.

The [final checks]({{ component_models_src_url }}/scripts/check_install.py#L333-L343) require readable files, exact mesh checksums and byte-identical copies of the checkout's provenance pages. The [relative file links]({{ component_models_src_url }}/scripts/check_install.py#L282-L308) in those pages must resolve to readable installed files. The check skips external URLs and links within the same page.

??? example "The installed files and the links between them"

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

The [Mesh checks job](#mesh-checks) uses Python's [`unittest` discovery]({{ component_models_src_url }}/.github/workflows/ci.yml#L63-L64) to find tests in the package's `tests/` directory. The 267 cases below follow discovery order by file. Within each file, the examples are grouped by topic and can differ from the order in which `unittest` runs the tests. Each example pairs a test input with the expected observation. The [25 mm caster tests](#the-25-mm-caster) check the shapes, while the [registration tests](#part-registrations) check how the picture scripts place them.

A fixture is the setup shared by tests. A probe is a point used to query a solid. For a distance check, distinguish the probe position from the allowed error. A probe can start well outside a solid and still have to match the expected distance very closely. Some tests specify an absolute tolerance with [`delta`]({{ component_models_src_url }}/tests/test_swivel_caster_25mm.py#L72-L77). Others use [`places`]({{ component_models_src_url }}/tests/test_port_depths.py#L66-L70), which rounds the difference to the stated number of decimal places before comparing with zero.

### Board connectors

The 9 tests in [`test_board_parts.py`]({{ component_models_src_url }}/tests/test_board_parts.py) build rows of contacts on a connector's tongue, the strip that carries the contacts. They also check the cut corner and lining of an opening and reject unknown material names. Follow the centre of a row as the tongue moves sideways.

<div role="img" aria-label="Contacts follow a displaced connector tongue" markdown="block">

```mermaid
graph LR
  T["Shift tongue"] --> R["Same count<br/>shifted mean"]
```

</div>

The [test input]({{ component_models_src_url }}/tests/test_board_parts.py#L21-L31) puts ten contacts on a 12 mm tongue shifted by 3 mm. [`contact_rows()`]({{ component_models_src_url }}/generators/board_parts.py#L281) must keep all ten. The [helper]({{ component_models_src_url }}/tests/test_board_parts.py#L40-L43) rounds the centres in millimetres to six decimal places. The test checks their mean with [`assertAlmostEqual`]({{ component_models_src_url }}/tests/test_board_parts.py#L54-L61) at its default precision.

```python title="test_board_parts.py" linenums="54"
--8<-- "{{ component_models_src_raw }}/tests/test_board_parts.py:54:61"
```

### Installed files

The 39 tests in [`test_check_install.py`]({{ component_models_src_url }}/tests/test_check_install.py) create temporary checkouts and install trees. They exercise the [install checks](#ros-builds) with matching files, changed pages, missing modules, broken links, read failures, directories and named pipes in place of files. They check exact paths, diagnostics or command results. Follow the case where the installed page becomes stale.

<div role="img" aria-label="A checkout edit leaves a stale installed page" markdown="block">

```mermaid
graph LR
  P["Matching pages"] -->|edit checkout| D["Report difference"]
```

</div>

The [fixture]({{ component_models_src_url }}/tests/test_check_install.py#L80-L95) writes the same page and link targets on both sides. The [test]({{ component_models_src_url }}/tests/test_check_install.py#L113-L117) adds one sentence in the checkout and expects exactly one problem.

```python title="test_check_install.py" linenums="113"
--8<-- "{{ component_models_src_raw }}/tests/test_check_install.py:113:117"
```

### Triangle comparisons

The 10 tests in [`test_check_meshes.py`]({{ component_models_src_url }}/tests/test_check_meshes.py) start with a [tetrahedron]({{ component_models_src_url }}/tests/test_check_meshes.py#L31-L54), a solid with four triangular faces. Some cases compare arrays. Others [write and read files]({{ component_models_src_url }}/tests/test_check_meshes.py#L108-L161). Follow the order of the corners. The illustration cycles A B C to B C A. The [test]({{ component_models_src_url }}/tests/test_check_meshes.py#L74) moves the last corner to the front, giving C A B. Both cycles preserve winding. Reversing the direction reverses the face.

<div role="img" aria-label="Two changes to the corner order of one triangular face" markdown="block">

```mermaid
graph LR
  A["A B C"] -->|cycle| B["B C A<br/>same face"]
  A -->|reverse| C["C B A<br/>opposite winding"]
```

</div>

The [comparison helper]({{ component_models_src_url }}/tests/test_check_meshes.py#L63-L66) uses the [mesh check's search bound](#mesh-checks). The cases cover rounding, missing or extra faces and a displaced corner. The [reversal test]({{ component_models_src_url }}/tests/test_check_meshes.py#L82-L84) expects exactly one winding diagnostic.

```python title="test_check_meshes.py" linenums="82"
--8<-- "{{ component_models_src_raw }}/tests/test_check_meshes.py:82:84"
```

### COLLADA corner normals

The 20 tests in [`test_collada_normals.py`]({{ component_models_src_url }}/tests/test_collada_normals.py) write a tetrahedron, then edit its XML. They check the integer pairs at each corner and trace the inputs through the references to the position and normal arrays. A [command test]({{ component_models_src_url }}/tests/test_collada_normals.py#L364-L388) checks that a malformed index gets reported while the other files still get checked.

<div role="img" aria-label="One normal index reused at every corner" markdown="block">

```mermaid
graph LR
  P["All normal<br/>indices set to 0"] --> R["Only first pair<br/>still matches"]
```

</div>

Follow the second entry in each pair in the [index list]({{ component_models_src_url }}/tests/test_collada_normals.py#L103-L117). The [test]({{ component_models_src_url }}/tests/test_collada_normals.py#L124-L131) sets every normal index to zero and expects the exact count of mismatches, one fewer than the number of corners.

```python title="test_collada_normals.py" linenums="124"
--8<-- "{{ component_models_src_raw }}/tests/test_collada_normals.py:124:131"
```

### Gearmotor

The 37 tests in [`test_dg01d_e_gearmotor.py`]({{ component_models_src_url }}/tests/test_dg01d_e_gearmotor.py) vary dimensions to check rejection of impossible parts, then examine materials, rounded edges, the housing, shaft, holes, fins and encoder cover. Trace the minimum and maximum x coordinates of the assembled mesh.

<div role="img" aria-label="The motor mesh spans the encoder cover and mounting tab" markdown="block">

```mermaid
graph LR
  A["All vertices"] --> B["Cover end<br/>to tab end"]
```

</div>

The [fixture]({{ component_models_src_url }}/tests/test_dg01d_e_gearmotor.py#L274-L286) builds the motor and groups vertices by sub-part. The [extent test]({{ component_models_src_url }}/tests/test_dg01d_e_gearmotor.py#L288-L294) compares both ends with the generator values and the tab end with half the drawing length. Each comparison allows [0.0001 mm]({{ component_models_src_url }}/tests/test_dg01d_e_gearmotor.py#L34).

```python title="test_dg01d_e_gearmotor.py" linenums="288"
--8<-- "{{ component_models_src_raw }}/tests/test_dg01d_e_gearmotor.py:288:294"
```

### Generator command

[`test_generators_command.py`]({{ component_models_src_url }}/tests/test_generators_command.py) contributes 21 cases. There are 17 test methods. The [`spawn` and `forkserver` subclasses]({{ component_models_src_url }}/tests/test_generators_command.py#L325-L357) each inherit two tests of temporary paths through symbolic links. Those cases repeat the path checks with different ways of starting worker processes.

The [fixture]({{ component_models_src_url }}/tests/test_generators_command.py#L100-L131) generates just the [camera]({{ component_models_src_url }}/tests/test_generators_command.py#L28-L34), copies the directory and puts a marker in a companion file. The cases exercise repeated part names, [`--check` and `--keep`](#regenerate-meshes), temporary directories and the [millimetre option](#output-directory-protection). Trace the marker through a failed comparison.

<div role="img" aria-label="Regeneration detects the marked file and preserves the marker" markdown="block">

```mermaid
graph LR
  F["Marked file"] -->|check| R["Failure<br/>marker stays"]
```

</div>

The [test]({{ component_models_src_url }}/tests/test_generators_command.py#L244-L250) expects exit code 1 and a message naming the changed file. [`assert_reference_unchanged()`]({{ component_models_src_url }}/tests/test_generators_command.py#L137-L144) compares the contents and directory timestamps exactly.

```python title="test_generators_command.py" linenums="244"
--8<-- "{{ component_models_src_raw }}/tests/test_generators_command.py:244:250"
```

### glTF colours

The 5 tests in [`test_gltf_colours.py`]({{ component_models_src_url }}/tests/test_gltf_colours.py) supply colour components in sRGB, the scale used for the COLLADA colours. They check conversion to linear values for glTF, unchanged black and white, and unchanged opacity. Follow the midtone through the power curve.

<div role="img" aria-label="Conversion of a midtone colour component" markdown="block">

```mermaid
graph LR
  S["sRGB 0.5"] --> L["Linear 0.214041"]
```

</div>

The [expected values]({{ component_models_src_url }}/tests/test_gltf_colours.py#L31-L40) are dimensionless. The [midtone test]({{ component_models_src_url }}/tests/test_gltf_colours.py#L56-L58) compares [`srgb_to_linear()`]({{ component_models_src_url }}/generators/mesh_export.py#L561) with 0.214041 to six decimal places. The [file test]({{ component_models_src_url }}/tests/test_gltf_colours.py#L68-L92) reads the material of a single triangle and requires the complete list of stored components to match exactly.

```python title="test_gltf_colours.py" linenums="56"
--8<-- "{{ component_models_src_raw }}/tests/test_gltf_colours.py:56:58"
```

### Jetson Nano

The 16 tests in [`test_jetson_nano.py`]({{ component_models_src_url }}/tests/test_jetson_nano.py) inspect the stacked HDMI and DisplayPort connectors and the seating of the module, screws and standoffs. Trace the probes from the clear opening into the wall. Separate cases check the cut corner that guides the plug and the spacing of the contacts.

<div role="img" aria-label="Probes on either side of a connector opening" markdown="block">

```mermaid
graph LR
  E["Opening edge"] -->|inside| A["Free space"]
  E -->|outside| B["Solid wall"]
```

</div>

The [fixture]({{ component_models_src_url }}/tests/test_jetson_nano.py#L56-L63) builds the stack once. The probes sit [0.1 mm behind the face and 0.05 mm either side of each edge]({{ component_models_src_url }}/tests/test_jetson_nano.py#L24-L25). The [HDMI test]({{ component_models_src_url }}/tests/test_jetson_nano.py#L65-L78) expects opposite answers for the two points at each boundary.

??? example "The opening and its four edges"

    [`assert_clear_opening()`]({{ component_models_src_url }}/tests/test_jetson_nano.py#L65-L78) checks both sides, the floor and the roof of the opening.

    ```python title="test_jetson_nano.py" linenums="65"
    --8<-- "{{ component_models_src_raw }}/tests/test_jetson_nano.py:65:78"
    ```

### Materials and triangle groups

The 10 tests in [`test_mesh_export.py`]({{ component_models_src_url }}/tests/test_mesh_export.py) group surfaces, assign triangles to sub-parts and check breadboard rail colours. They require the specified material order and triangle counts. An unknown material or a misspelled classification must raise an error. Follow the two steel pieces into one surface.

<div role="img" aria-label="Group three input triangles in material order" markdown="block">

```mermaid
graph LR
  P["Steel, gold, steel"] --> S["Gold first<br/>then both steel"]
```

</div>

The [test]({{ component_models_src_url }}/tests/test_mesh_export.py#L55-L63) gives [`surfaces_by_material()`]({{ component_models_src_url }}/generators/mesh_export.py#L266) three single triangles. The [material order]({{ component_models_src_url }}/tests/test_mesh_export.py#L26) puts gold first even though the input begins with steel.

```python title="test_mesh_export.py" linenums="55"
--8<-- "{{ component_models_src_raw }}/tests/test_mesh_export.py:55:63"
```

### Millimetre file selection

The 6 tests in [`test_millimetre_checker.py`]({{ component_models_src_url }}/tests/test_millimetre_checker.py) set up [two parts with tetrahedra in metres]({{ component_models_src_url }}/tests/test_millimetre_checker.py#L56-L78). They write selected millimetre files and run the [comparison script](#millimetre-collada-files) as a separate process. Follow the case with one file and no selection.

<div role="img" aria-label="Default selection includes the absent second part" markdown="block">

```mermaid
graph LR
  F["First file only"] -->|check all| M["Second missing"]
```

</div>

The [missing file test]({{ component_models_src_url }}/tests/test_millimetre_checker.py#L89-L96) checks the exit code and the path in the report. Other cases check exact counts, repeated selections, an extra file and an unknown part name.

```python title="test_millimetre_checker.py" linenums="89"
--8<-- "{{ component_models_src_raw }}/tests/test_millimetre_checker.py:89:96"
```

### Port depths

The 10 tests in [`test_port_depths.py`]({{ component_models_src_url }}/tests/test_port_depths.py) probe ports on the Jetson Nano and Raspberry Pi and check that the USB-C tongue joins its root as a single solid with the expected shoulder and volume. Follow a ray into the HDMI opening beside the tongue.

<div role="img" aria-label="Depth from a connector face to its insulator" markdown="block">

```mermaid
graph LR
  A["Outside port"] -->|beside tongue| B["First solid<br/>insulator"]
```

</div>

[`first_solid()`]({{ component_models_src_url }}/tests/test_port_depths.py#L36-L60) steps to the first solid and halves the interval between free space and material. The [HDMI case]({{ component_models_src_url }}/tests/test_port_depths.py#L66-L80) adds the [0.5 mm starting distance]({{ component_models_src_url }}/tests/test_port_depths.py#L24) in front of the opening to the expected depth. The difference in millimetres must round to zero at three decimal places.

??? example "Finding the insulator beside the tongue"

    The [depth assertion and HDMI test]({{ component_models_src_url }}/tests/test_port_depths.py#L66-L80) show the start point and the expected distance along the ray.

    ```python title="test_port_depths.py" linenums="66"
    --8<-- "{{ component_models_src_raw }}/tests/test_port_depths.py:66:80"
    ```

### Part registrations

The 7 tests in [`test_registrations.py`]({{ component_models_src_url }}/tests/test_registrations.py) compare the [generator list]({{ component_models_src_url }}/generators/__init__.py#L11-L23) with the [picture scripts](index.md#pictures-of-a-part). They require a view and frame figure for each part, one placement in the overview, both picture files, a provenance page and the README link. These tests check entries and file existence. They do not compare pixels.

Follow the caster offsets to two different outputs. Both the 25 mm and 30 mm casters have [placement and frame checks]({{ component_models_src_url }}/tests/test_registrations.py#L42-L66).

<div role="img" aria-label="One set of caster parameters supplies two sets of picture checks" markdown="block">

```mermaid
graph LR
  C["Caster parameters"] --> A["Mesh paths<br/>and offsets"]
  C --> B["Bores, plane<br/>and labels"]
```

</div>

The [placement test]({{ component_models_src_url }}/tests/test_registrations.py#L42-L52) expects the exact COLLADA paths and translations in metres. The wheel's x offset includes the swivel offset. The [frame test]({{ component_models_src_url }}/tests/test_registrations.py#L54-L66) compares the four bore centres without regard to order, the plane's normal and height, and the ordered labels.

??? example "The caster placements and the frame picture"

    The [first test]({{ component_models_src_url }}/tests/test_registrations.py#L42-L52) compares the three translations with the generator parameters divided by 1000.

    ```python title="test_registrations.py" linenums="42"
    --8<-- "{{ component_models_src_raw }}/tests/test_registrations.py:42:52"
    ```

    The [second test]({{ component_models_src_url }}/tests/test_registrations.py#L54-L66) calls the figure function and checks the marks in the base frame.

    ```python title="test_registrations.py" linenums="54"
    --8<-- "{{ component_models_src_raw }}/tests/test_registrations.py:54:66"
    ```

### Laser scanner

The 2 tests in [`test_rplidar_a1.py`]({{ component_models_src_url }}/tests/test_rplidar_a1.py) use [cubes with 1 mm edges]({{ component_models_src_url }}/tests/test_rplidar_a1.py#L18-L23) for the connector and its contact. Follow the material names into the scanner's [`sub_part()`]({{ component_models_src_url }}/generators/rplidar_a1.py#L426). Each cube must contribute exactly 12 triangles. The output must place the connector first.

<div role="img" aria-label="Two cubes give two ordered surfaces" markdown="block">

```mermaid
graph LR
  C["Contact and<br/>connector"] --> S["Connector first<br/>contact second"]
```

</div>

The [two cases]({{ component_models_src_url }}/tests/test_rplidar_a1.py#L29-L40) show the expected order and the error when [`contact`]({{ component_models_src_url }}/tests/test_rplidar_a1.py#L31) is misspelled as [`contacts`]({{ component_models_src_url }}/tests/test_rplidar_a1.py#L37-L40). The error must name the sub-part and the bad key.

```python title="test_rplidar_a1.py" linenums="29"
--8<-- "{{ component_models_src_raw }}/tests/test_rplidar_a1.py:29:40"
```

### The 30 mm caster

The 3 tests in [`test_swivel_caster.py`]({{ component_models_src_url }}/tests/test_swivel_caster.py) build the [30 mm fork and wheel]({{ component_models_src_url }}/tests/test_swivel_caster.py#L35-L49), then centre the wheel on the axle. Follow the wheel to the two intersection checks. Both shared volumes must be exactly zero. A fork narrowed into the hub must raise an error.

<div role="img" aria-label="Wheel checked against the arms and axle separately" markdown="block">

```mermaid
graph LR
  W["Centred wheel"] --> F["Arm gap"]
  W --> A["Bore clearance"]
```

</div>

The [clearance tests]({{ component_models_src_url }}/tests/test_swivel_caster.py#L57-L65) compare the nearest distances with [the difference in half widths and a radial gap of 0.1 mm]({{ component_models_src_url }}/tests/test_swivel_caster.py#L22-L26). Both allow 0.001 mm.

```python title="test_swivel_caster.py" linenums="57"
--8<-- "{{ component_models_src_raw }}/tests/test_swivel_caster.py:57:65"
```

### The 25 mm caster

The 41 tests in [`test_swivel_caster_25mm.py`]({{ component_models_src_url }}/tests/test_swivel_caster_25mm.py) work on CadQuery solids. The [fixture]({{ component_models_src_url }}/tests/test_swivel_caster_25mm.py#L62-L70) builds the [base, fork and wheel](index.md#dimensions-and-build-order) once. The wheel moves to the axle in the **fork frame**. The largest fixed steel solid supplies the plate, so a probe aimed at the plate cannot land on a separate bearing ball.

```python title="test_swivel_caster_25mm.py" linenums="62"
--8<-- "{{ component_models_src_raw }}/tests/test_swivel_caster_25mm.py:62:70"
```

Trace the two translations separately. The wheel tests use the fork as their reference. Only the [fixed steel clearance test]({{ component_models_src_url }}/tests/test_swivel_caster_25mm.py#L203-L208) moves the fork steel into the base frame. That check covers the wheel pointing straight back. The [picture registrations](#part-registrations) separately check the assembled offsets in metres.

<div role="img" aria-label="The two frame translations used by the caster tests" markdown="block">

```mermaid
graph TD
  W["Wheel at origin"] -->|move to axle| F["Wheel in fork frame"]
  S["Fork steel"] -->|move to swivel| B["Steel in base frame"]
  F --> G["Hub and bore gaps"]
  B --> C["Fixed steel gap"]
```

</div>

The [test constants]({{ component_models_src_url }}/tests/test_swivel_caster_25mm.py#L18-L50) distinguish caliper readings from design choices. For a typical [surface probe]({{ component_models_src_url }}/tests/test_swivel_caster_25mm.py#L72-L77), the test places a point 0.2 mm outside the expected surface and checks the distance to the nearest solid. The allowed difference is **0.001 mm**. That is a numerical tolerance on the geometry. The caliper's accuracy is a separate matter.

| Cases | What the tests do | Expected result |
|--:|:--|:--|
| 8 | [Locate the standoffs, bores, plate, kingpin and screw heads]({{ component_models_src_url }}/tests/test_swivel_caster_25mm.py#L85-L172) | Four centres at the inferred spacing, through holes in the lugs, blind bores in the standoffs, the specified outline, rounds and recesses. |
| 3 | [Probe the stepped cap and the underside of the cup, then position the fork]({{ component_models_src_url }}/tests/test_swivel_caster_25mm.py#L174-L208) | The cap leaves the lower head exposed. A wider step would reach steel. The single valid fork solid clears the fixed steel by more than 0.001 mm. |
| 6 | [Read the placed wheel's bounds and probe both sides]({{ component_models_src_url }}/tests/test_swivel_caster_25mm.py#L210-L280) | The diameter and overall height match the readings. The hub projects past the recessed faces. The crown falls away to the rounded shoulders. |
| 7 | [Probe the arm faces, folds and bridge and check the trimmed outline]({{ component_models_src_url }}/tests/test_swivel_caster_25mm.py#L282-L381) | The flat arms have the measured span and thickness. Points on opposite sides of the flared faces find steel and free space. The bridge clears the tread. |
| 2 | [Probe both axle ends]({{ component_models_src_url }}/tests/test_swivel_caster_25mm.py#L383-L411) | The 9.3 mm end has a shoulder and dome on the negative y side. The 7 mm end has a recessed centre on the positive y side. The [side assignments and shapes are estimates]({{ component_models_src_url }}/provenance/swivel_caster_25mm.md#fork-and-axle). |
| 13 | [Substitute incompatible dimensions]({{ component_models_src_url }}/tests/test_swivel_caster_25mm.py#L413-L506) | The constructor or build rejects interference, misplaced arms, impossible bends, a cap too deep or wide, an oversized axle round or incompatible tread and dish shapes. Each case checks the error message. |
| 2 | [Intersect the placed wheel with the steel and axle separately]({{ component_models_src_url }}/tests/test_swivel_caster_25mm.py#L508-L516) | Both shared volumes are exactly zero. The distances must also match the design clearances. |

#### Mounting pattern

The [test inputs]({{ component_models_src_url }}/tests/test_swivel_caster_25mm.py#L18-L29) give outside screw spans of 28.5 mm and 34.5 mm. Subtract the 5 mm head diameter once from each span. The centres are 23.5 mm apart along x and 29.5 mm apart along y. The test halves each spacing about the [swivel axis](index.md#the-25-mm-swivel-caster). The [standoff test]({{ component_models_src_url }}/tests/test_swivel_caster_25mm.py#L85-L95) checks the count and compares the set of centres after rounding the coordinates in millimetres to three decimal places. The length and top height use the distance tolerance.

```python title="test_swivel_caster_25mm.py" linenums="85"
--8<-- "{{ component_models_src_raw }}/tests/test_swivel_caster_25mm.py:85:95"
```

#### Wheel, bridge and arms

The [wheel test]({{ component_models_src_url }}/tests/test_swivel_caster_25mm.py#L210-L222) checks the 25.5 mm diameter and the 45 mm distance from the open standoff ends to the bottom of the tread. The side probes use a [tentative width of 12.71 mm]({{ component_models_src_url }}/provenance/swivel_caster_25mm.md#measurements). The caliper may have touched the hub.

??? example "The wheel bounds and side probes"

    The [two height assertions]({{ component_models_src_url }}/tests/test_swivel_caster_25mm.py#L210-L222) use the vertical span and the lowest point of the translated wheel. The loop probes the narrow flat on both sides.

    ```python title="test_swivel_caster_25mm.py" linenums="210"
    --8<-- "{{ component_models_src_raw }}/tests/test_swivel_caster_25mm.py:210:222"
    ```

For the [arm flares]({{ component_models_src_url }}/tests/test_swivel_caster_25mm.py#L298-L309), the test samples sections near the rim and partway down the bend. [`assert_arm_faces()`]({{ component_models_src_url }}/tests/test_swivel_caster_25mm.py#L289-L296) brackets each expected face with points [0.05 mm]({{ component_models_src_url }}/tests/test_swivel_caster_25mm.py#L49) to either side. The point towards the middle of the sheet must lie in steel, the other in free space.

```python title="test_swivel_caster_25mm.py" linenums="289"
--8<-- "{{ component_models_src_raw }}/tests/test_swivel_caster_25mm.py:289:296"
```

The [bridge test]({{ component_models_src_url }}/tests/test_swivel_caster_25mm.py#L341-L356) probes from the top of the tread. The [axle height and radius](index.md#the-25-mm-swivel-caster) put the tread top at −17.25 mm + 12.75 mm = −4.5 mm. The [estimated underside]({{ component_models_src_url }}/generators/swivel_caster_25mm.py#L199) is at −3.75 mm, leaving 0.75 mm. The [rejection case]({{ component_models_src_url }}/tests/test_swivel_caster_25mm.py#L413-L417) moves the underside to the tread top and expects a [`ValueError`]({{ component_models_src_url }}/generators/swivel_caster_25mm.py#L283-L284) that names the missing clearance.

```python title="test_swivel_caster_25mm.py" linenums="413"
--8<-- "{{ component_models_src_raw }}/tests/test_swivel_caster_25mm.py:413:417"
```

#### Clearances at the axle

The [measured arm span and thickness]({{ component_models_src_url }}/tests/test_swivel_caster_25mm.py#L31-L39) leave 18 mm − 2 × 1.4 mm = 15.2 mm between the arms. Half that gap minus the [estimated hub half width]({{ component_models_src_url }}/generators/swivel_caster_25mm.py#L225) gives 7.6 mm − 7.2 mm = **0.4 mm** per side. The [bore]({{ component_models_src_url }}/generators/swivel_caster_25mm.py#L233) has **0.1 mm** of [radial clearance]({{ component_models_src_url }}/generators/swivel_caster_25mm.py#L214-L215) around the shaft.

The [intersection tests]({{ component_models_src_url }}/tests/test_swivel_caster_25mm.py#L508-L516) require both zero shared volume and the expected [nearest distances]({{ component_models_src_url }}/tests/test_swivel_caster_25mm.py#L79-L83) within 0.001 mm. A wheel just touching an arm could pass the volume check alone.

```python title="test_swivel_caster_25mm.py" linenums="508"
--8<-- "{{ component_models_src_raw }}/tests/test_swivel_caster_25mm.py:508:516"
```

### The 65 mm drive wheel

The 31 tests in [`test_tt_motor_wheel_65mm.py`]({{ component_models_src_url }}/tests/test_tt_motor_wheel_65mm.py) check the rounded bulges and notches around the hub, the curved ends, the pin seats and the fit of the hub and fins. They also cut material from a rim to check that [lost features are detected]({{ component_models_src_url }}/tests/test_tt_motor_wheel_65mm.py#L348-L404). Trace the radius from the axis to the bottom of a notch.

<div role="img" aria-label="The notch bottom must stay outside the hub tube" markdown="block">

```mermaid
graph LR
  N["Notch radius"] --> R["Near design value<br/>and outside tube"]
```

</div>

The [test target]({{ component_models_src_url }}/tests/test_tt_motor_wheel_65mm.py#L29-L33) for [`notch_bottom()`]({{ component_models_src_url }}/generators/tt_motor_wheel_65mm.py#L818) is a design radius of 6.03 mm. The [two assertions]({{ component_models_src_url }}/tests/test_tt_motor_wheel_65mm.py#L162-L167) allow a difference of 0.005 mm and require a radius strictly larger than the tube's.

```python title="test_tt_motor_wheel_65mm.py" linenums="162"
--8<-- "{{ component_models_src_raw }}/tests/test_tt_motor_wheel_65mm.py:162:167"
```
