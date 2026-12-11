# Glossary

This page lists the terms and abbreviations that this site uses, each with a link to the page that explains the term. On the site's pages, many abbreviations, such as URDF, show their meaning when you hover over them. On a touchscreen, where hovering isn't possible, look them up in this list.

{% for t in glossary | sort(attribute='term', case_sensitive=False) %}
**{{ t.term }}**{% if t.expansion is defined %}, {{ t.expansion }}{% endif %}
:   {{ t.definition }}{% if t.link is defined %} [More]({{ t.link }}){% endif %}

{% endfor %}

The definitions come from [`includes/glossary.yml`](https://github.com/ros-mobile-robots/ros-mobile-robots.github.io/blob/main/includes/glossary.yml), the same file as the tooltips. To add a term, add it there.
