# Legal, privacy, and operational security

This is a safety and compliance outline, not legal advice. Get local counsel and the relevant authority's guidance for your jurisdiction and site.

## Legal and privacy

Check drone registration, remote ID, operator rules, flight restrictions, airspace, altitude, line of sight, and insurance. Indoor rules vary by building and country.

Surveillance and privacy law may restrict recording people, especially in private spaces, bedrooms, or areas with a reasonable expectation of privacy. Some jurisdictions require consent or limit retention. Do not assume a personal use exception.

Practice data minimization: camera video only when needed, no audio by default, redaction or blanking where possible, short retention, encrypted storage, access control, and a deletion process. Post a clear notice at the site where required. Avoid recording visitors, workers, or bystanders beyond the mission.

The threat detection is an alert. It should not automate kinetic action, and it should not make high-stakes decisions without a human. Check insurance and liability before flight. A drone over people or property carries different risk.

## Operational security

RF emissions are detectable. BLE, WiFi, and MAVLink radios can be scanned, directioned, jammed, or spoofed. Concealment and resilience trade off. A drone that looks like a consumer toy is not hidden from a determined operator.

Use encrypted links and authenticated commands. MAVLink 2 signing, BLE pairing and encryption, and TLS for any IP link help. Rotate keys, sign firmware and updates, and use secure boot and tamper detection where possible.

Minimize telemetry and identifiers. Use rotating IDs, avoid cloud dependencies, and keep logs local and encrypted. The drone's radio footprint is a signature; plan for direction finding and jamming.

The phone app is an attack surface. Use pairing codes, per-device certificates, certificate pinning, no hardcoded secrets, update signing, and a clear unpair and revoke flow. Treat the phone as trusted but compromiseable.

Encrypt video and telemetry in transit and at rest. The HTML trace contains coordinates and phone positions. Treat it as sensitive and redact before sharing.

Secure the physical machine: mount, tamper screws, antenna, battery, and storage. A stolen drone with logs is a risk.

Detection of other surveillance systems: RF scanning can find Wi-Fi and BLE devices. Vision can find cameras, LEDs, and arrays. These are indicators, not proof. False positives are likely. Alert the user, do not attack, and log the evidence with timestamps and confidence. A surveillance-system classification should require multiple signals and human review.

## Threat model sketch

| Asset | Threat | Impact | Mitigation |
| --- | --- | --- | --- |
| Aircraft and payload | hijack, jamming, spoofing | loss of control, crash | signed links, flight controller failsafes, geofence, redundancy |
| Phone and app | stolen phone, malicious app | unauthorized commands, data leak | pairing, certificates, revocation, least privilege |
| Video and telemetry | interception, storage theft | privacy loss, location disclosure | encryption, retention limits, secure storage |
| Mission data | tampering | bad path or landing | signed plans, integrity checks, human confirmation |
| Operator | RF detection, pursuit | exposure | OPSEC plan, minimal emissions, legal and security review |

The safety case should include a human in the loop for the final approach and any threat response unless there is a validated autonomous safety case. The current simulation is not that case.

## Safe operations

Fly only where you are allowed and where failure does not hit people or property. Use a spotter, a pre-flight checklist, and a defined recovery area. Test link loss, low battery, no path, and localization loss before flight. Keep the 1.5 m phone keep-out and the obstacle clearance in the planner and in the app. Log enough to reconstruct a flight, but not more personal data than needed. Stop when the legal, privacy, or security conditions change.