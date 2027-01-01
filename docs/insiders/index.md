<!--
---
template: overrides/main.html
title: Insiders
---
-->

# Insiders

Diffbot and Remo follow the __sponsorware__ release strategy, which means
that new features are first exclusively released to sponsors as part of
[Insiders]. Read on to learn [what sponsorships achieve],
[how to become a sponsor] to get access to Insiders, and
[what's in for you][available features]!

<iframe width="560" height="315" data-consent-src="https://www.youtube-nocookie.com/embed/6aAEbtfVbAk" title="YouTube video player" frameborder="0" allow="accelerometer; autoplay; clipboard-write; encrypted-media; gyroscope; picture-in-picture" allowfullscreen></iframe>

  [Insiders]: #sponsor-access-and-public-releases
  [what sponsorships achieve]: #what-sponsorships-achieve
  [how to become a sponsor]: #how-to-become-a-sponsor
  [available features]: #available-features

## Sponsor access and public releases

DiffBot and Remo Insiders are private forks of DiffBot and Remo respectively, hosted as
a private GitHub repository. Almost[^1] all new features are developed as part of
these forks, which means that they are immediately available to all eligible
sponsors, as they are made collaborators of this repository.

  [^1]:
    In general, every new feature is first exclusively released to sponsors, but
    sometimes upstream dependencies enhance
    existing features that must be supported by DiffBot.

Every feature is tied to a [funding goal] in monthly subscriptions. When a
funding goal is hit, the features that are tied to it are merged back into
DiffBot or Remo and released for general availability, making them available
to all users. Bugfixes are always released in tandem.

Sponsorships start as low as [__$10 a month__][how to become a sponsor].[^2]

  [^2]:
    Note that $10 a month is the minimum amount to become eligible for
    Insiders. While GitHub Sponsors also allows to sponsor lower amounts or
    one-time amounts, those can't be granted access to Insiders due to
    technical reasons.

## What sponsorships achieve

Sponsorships make this project sustainable, as they buy the maintainers of this
project time – a very scarce resource – which is spent on the development of new
features, bug fixing, stability improvement, issue triage and general support.
The biggest bottleneck in Open Source is time.[^3]

  [^3]:
    Making an Open Source project sustainable is exceptionally hard: maintainers
    burn out, projects are abandoned. That's not great and very unpredictable.
    The sponsorware model ensures that if you decide to use DiffBot or Remo,
    you can be sure that bugs are fixed quickly and new features are added
    regularly.

<!-- If you're unsure if you should sponsor this project, check out the list of
[completed funding goals] to learn whether you're already using features that
were developed with the help of sponsorships. You're most likely using at least
a handful of them, [thanks to our awesome sponsors]!

  [completed funding goals]: #goals-completed
  [thanks to our awesome sponsors]: #how-to-become-a-sponsor
-->
## How to become a sponsor

Thanks for your interest in sponsoring! In order to become an eligible sponsor
with your GitHub account, visit [fjp's sponsor profile], and complete
a sponsorship of __$10 a month or more__. You can use your individual or
organization GitHub account for sponsoring.

<!-- __Important__: If you're sponsoring @fjp through a GitHub organization,
please send a short email to ros@fjp.at with the name of your
organization and the GitHub account of the individual that should be added as a 
collaborator.[^4] -->

You can cancel your sponsorship anytime.[^5]

<!--  [^4]:
    It's currently not possible to grant access to each member of an
    organization, as GitHub only allows for adding users. Thus, after
    sponsoring, please send an email to ros@fjp.at, stating which
    account should become a collaborator of the Insiders repository. We're
    working on a solution which will make access to organizations much simpler.
    To ensure that access is not tied to a particular individual GitHub account,
    create a bot account (i.e. a GitHub account that is not tied to a specific
    individual), and use this account for the sponsoring. After being added to
    the list of collaborators, the bot account can create a private fork of the
    private Insiders GitHub repository, and grant access to all members of the
    organizations.
-->

  [^5]:
    If you cancel your sponsorship, GitHub schedules a cancellation request
    which will become effective at the end of the billing cycle. This means
    that even though you cancel your sponsorship, you will keep your access to
    Insiders as long as your cancellation isn't effective. All charges are
    processed by GitHub through Stripe. As we don't receive any information
    regarding your payment, and GitHub doesn't offer refunds, sponsorships are
    non-refundable.

[:octicons-heart-fill-24: Become a sponsor][fjp's sponsor profile]{ .md-button .md-button--primary }


<div class="mdx-sponsorship" data-mdx-component="sponsorship" hidden>
  <div class="mdx-sponsorship__list"></div>
  <small>
    If you sponsor publicly, you're automatically added here with a link to
    your profile and avatar to show your support for DiffBot and Remo.
    Alternatively, if you wish to keep your sponsorship private, you'll be a
    silent +1. You can select visibility during checkout and change it
    afterwards.
  </small>
</div>

  [fjp's sponsor profile]: https://github.com/sponsors/fjp

## Available features

The following features are solely available via DiffBot and Remo Insiders:

<div class="mdx-columns" markdown>

- [x] [Remo's STL files in a private Git repository](#remo-stl-files) :material-new-box:
- [x] [TBA] :material-new-box:
- [x] [TBA]

</div>

### Remo STL files

The public [Remo Description](../packages/remo_description.md) only has empty placeholders for Remo's STL files. There are two ways to get the real files:

--8<-- "includes/remo-stl-options.md"

Remo Insiders is the private repository [`remo_description_insiders`](https://github.com/ros-mobile-robots/remo_description_insiders), a version of Remo Description with all of Remo's STL files, stored with Git LFS. The link only works once you have access. Then:

1. Set up Git LFS and GitHub authentication, as described in [Git and GitHub](../getting-started/git-and-github.md#private-repositories-and-git-lfs-optional).
2. Clone it into your ROS workspace's `src` folder instead of the public `remo_description`. Both contain a package named `remo_description`, so keep only one of them in the workspace:

    ```console
    git clone https://github.com/ros-mobile-robots/remo_description_insiders.git
    ```

The dev container imports the public repository; using Remo Insiders there is planned in [diffbot#104](https://github.com/ros-mobile-robots/diffbot/issues/104).

## Funding <span class="mdx-sponsorship-total" data-mdx-component="sponsorship-total"></span>

### Goals

The following section lists all funding goals. Each goal contains a list of
features prefixed with a checkmark symbol, denoting whether a feature is
:octicons-check-circle-fill-24:{ style="color: #00e676" } already available or 
:octicons-check-circle-fill-24:{ style="color: var(--md-default-fg-color--lightest)" } planned, but not yet implemented. When the funding goal is hit, the features
are released for general availability.

#### $ 500 – Bärglistock

- [ ] PID tuning on MCU using topic instead of requiring re-flashing
- [ ] Remo: RPLidar 1 lidar platform
- [ ] Add tutorials to documentation

#### $ 1,000 – Mont Durand

- [ ] Raspberry Pi Camera support
- [ ] Reset odometry

#### $ 2,000 – Eiger

- [ ] IMU support
- [ ] OAK-1 support
- [ ] OAK-D support

#### $ 2,500 – Castor

- [ ] Display (HMI) support
- [ ] Add `diffbot_mbf` package using `move_base_flex`, the improved version of `move_base`

#### $ 5,000 – Nordend

- [ ] ROS 2


### Goals completed

This section lists all funding goals that were previously completed, which means
that those features were part of Insiders, but are now generally available and
can be used by all users.

#### $ 0 – Schneestock

- [x] Documentation using Material for MkDocs
- [x] Make use of rosdep for system dependencies
- [x] [Parametrize sensor description when using standard laser instead of gpu laser](https://github.com/ros-mobile-robots/diffbot/issues/27)
- [x] vcstool to simplify external dependency installation

## Frequently asked questions

### Payment

_We don't want to pay for sponsorship every month. Are there any other options?_

Yes. You can sponsor on a yearly basis by [switching your GitHub account to a
yearly billing cycle][billing cycle]. If for some reason you cannot do that, you
could also create a dedicated GitHub account with a yearly billing cycle, which
you only use for sponsoring (some sponsors already do that).

If you have any problems or further questions, please reach out to
ros@fjp.at.

  [billing cycle]: https://docs.github.com/en/github/setting-up-and-managing-billing-and-payments-on-github/changing-the-duration-of-your-billing-cycle

### Terms

_Are we allowed to use Insiders under the same terms and conditions as
DiffBot and Remo?_

Yes, for Insiders code covered by the [BSD 3-Clause License]. You may use
that code in public, private or commercial projects under the terms of the
license. The license doesn't cover the [wheel model](#wheel-model).

- You may fork or mirror the Insiders source code privately. Please
  __don't distribute the source code__ so that sponsors get early access
  to new features.

- If you cancel, you keep access until the end of the billing cycle. After
  that, you lose access to the private repository and future updates. You may
  keep using the last version you obtained for as long as you like. Just
  remember that [GitHub deletes private forks].

#### Wheel model

DiffBot and Remo use [Wheel D65x25](https://grabcad.com/library/wheel-d65x25-1)
by GrabCAD user KlimukVI. In Remo Insiders, the file is
`meshes/components/wheel.stl`.

Keep the Insiders STL and any model data made from it private. This includes
meshes converted to other formats or embedded in other files. To show someone
where to get the wheel, send a link to [DiffBot's public copy](https://github.com/ros-mobile-robots/diffbot/blob/f5f282eed7b6a2b146d40c7d5fd641b8a339a77d/diffbot_description/meshes/components/wheel.stl).

For non-commercial public use, such as showing a rendered image in a class
presentation, [GrabCAD's terms](https://help.grabcad.com/article/246-how-can-models-be-used-and-shared)
require you to credit the creator and link to the original model on GrabCAD.

Commercial use of the wheel model requires the creator's explicit permission
and credit to both GrabCAD and the creator. Sponsorship doesn't grant
commercial rights to the wheel model.

The wheel's terms leave the licenses of other files unchanged.

  [BSD 3-Clause License]: https://github.com/ros-mobile-robots/diffbot/blob/noetic-devel/LICENSE
  [GitHub deletes private forks]: https://docs.github.com/en/github/setting-up-and-managing-your-github-user-account/removing-a-collaborator-from-a-personal-repository
